"""Onboard (firmware-equivalent) fault supervisor, FDIR level L2.

It acts only on raw readings, load commands, the host heartbeat and L0 plausibility
events, so it keeps working with the ground segment disconnected. All timing comes
from message time.

The supervisor is the single authority over loads: actuators and plant models must
apply only the ``LoadCommand`` envelopes it emits (``source_id == SOURCE_ID``).
Every other ``LoadCommand`` is a request that it forwards, clamps or blocks.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    Mode,
    PowerReading,
    Severity,
    SourceKind,
    Stage,
    ThermalReading,
)

from .config import DEFAULT_SPACECRAFT, FDIR_CONFIG_DIR, LoadPolicy, SpacecraftLimits, load_yaml
from .modes import Emitter, ModeMachine

SOURCE_ID = "onboard.supervisor"


@dataclass
class _NodeState:
    temp_c: float = -math.inf
    red_count: int = 0
    crit_count: int = 0
    yellow: bool = False
    red: bool = False
    critical: bool = False


@dataclass
class _PowerState:
    over_since_us: int | None = None
    tripped: bool = False
    over: bool = False


class Supervisor(Stage):
    """Limit monitor, telemetry watchdog, load shedder and mode owner."""

    def __init__(self, limits: SpacecraftLimits, rules: dict[str, Any], policy: LoadPolicy,
                 kind: SourceKind = SourceKind.SIM, self_test_ok: bool = True) -> None:
        self.limits = limits
        self.rules = rules
        self.policy = policy
        self.kind = kind
        self.self_test_ok = self_test_ok
        self.reset()

    @classmethod
    def from_config(cls, spacecraft: str | Path = DEFAULT_SPACECRAFT,
                    rules: str | Path = FDIR_CONFIG_DIR / "supervisor.yaml",
                    modes: str | Path = FDIR_CONFIG_DIR / "modes.yaml",
                    kind: SourceKind = SourceKind.SIM, self_test_ok: bool = True) -> Supervisor:
        return cls(SpacecraftLimits.from_yaml(spacecraft), load_yaml(rules), LoadPolicy.from_yaml(modes),
                   kind=kind, self_test_ok=self_test_ok)

    def reset(self) -> None:
        self._emit = Emitter(SOURCE_ID, self.kind)
        self.machine = ModeMachine(self._emit)
        self.commanded: dict[str, float] = dict(self.limits.nominal_w)
        self.isolated: set[str] = set()
        self.faulted_groups: set[str] = set()
        self._nodes: dict[str, _NodeState] = {}
        self._power: dict[str, _PowerState] = {}
        self._t_us: int | None = None
        self._heartbeat_us: int | None = None
        self.host_lost = False

    # ---------------------------------------------------------------- queries
    @property
    def mode(self) -> Mode:
        return self.machine.mode

    def hot_nodes(self) -> list[str]:
        """Nodes currently at or above their red limit (or not yet back below hysteresis)."""
        return sorted(n for n, s in self._nodes.items() if s.red or s.temp_c >= self.limits.limit_c[n])

    def recover_blockers(self) -> list[str]:
        """Active limit breaches that forbid ``MODE_RECOVER``."""
        out = [f"thermal.{n}" for n in self.hot_nodes()]
        out += [f"power.{g}" for g, s in sorted(self._power.items()) if s.over]
        return out

    # ----------------------------------------------------------------- inputs
    def process(self, env: Envelope) -> list[Envelope]:
        if env.source_id == SOURCE_ID:
            return []
        p = env.payload
        out = self.tick(env.t_aligned_us)
        t = self._t_us
        assert t is not None
        if isinstance(p, ThermalReading):
            out += self._thermal(t, p)
        elif isinstance(p, PowerReading):
            out += self._power_check(t, p)
        elif isinstance(p, LoadCommand):
            out += self.command_load(p.group, p.power_w, t)[1]
        elif isinstance(p, Housekeeping):
            if p.params.get(self.rules["heartbeat"]["param"]):
                self._heartbeat_us = t
                self.host_lost = False
        elif isinstance(p, Event):
            out += self._isolate(t, p)
        return out

    def tick(self, t_us: int) -> list[Envelope]:
        """Advance message time (never backwards): boot self-test and host watchdog."""
        out: list[Envelope] = []
        first = self._t_us is None
        t = t_us if first else max(t_us, self._t_us)
        self._t_us = t
        hb = self.rules["heartbeat"]
        if first:
            if hb["require_from_boot"]:
                self._heartbeat_us = t
            if self.rules["self_test"]["auto"]:
                out += self.run_self_test(self.self_test_ok, t)
        if (not self.host_lost and self._heartbeat_us is not None
                and t - self._heartbeat_us > hb["timeout_s"] * 1e6):
            self.host_lost = True
            age = (t - self._heartbeat_us) / 1e6
            out.append(self._event(t, "FDIR_HOST_LOST", Severity.HIGH, "host.heartbeat",
                                   f"no host heartbeat for {age:.1f} s", "L2", age, hb["timeout_s"], "safe"))
            out += self._go_safe(t, "host lost")
        return out

    def run_self_test(self, ok: bool, t_us: int) -> list[Envelope]:
        """Leave BOOT: NOMINAL on success, SURVIVAL on failure."""
        if self.mode is not Mode.BOOT:
            return []
        to = Mode.NOMINAL if ok else Mode.SURVIVAL
        out = [self.machine.transition(to, f"self-test {'ok' if ok else 'fail'}", t_us)]
        if not ok:
            return out + self._apply_policy(t_us)
        # faults latched while still in BOOT must not be lost
        if self.host_lost or self.hot_nodes():
            out += self._go_safe(t_us, "fault present at end of self-test")
        return out

    def command_load(self, group: str, power_w: float, t_us: int) -> tuple[bool, list[Envelope]]:
        """Handle a load request. Returns (accepted unchanged, envelopes)."""
        channel = f"power.{group}"
        if group not in self.limits.nominal_w or not math.isfinite(power_w) or power_w < 0:
            return False, [self._blocked(t_us, channel, power_w, 0.0, "rejected")]
        cap = 0.0 if group in self.faulted_groups else self.policy.cap_w(self.mode, group)
        if power_w <= cap:
            self.commanded[group] = power_w
            return True, [self._emit(t_us, LoadCommand(group, power_w))]
        if cap <= 0.0:
            return False, [self._blocked(t_us, channel, power_w, cap, "blocked")]
        self.commanded[group] = cap
        return False, [self._blocked(t_us, channel, power_w, cap, "clamped"),
                       self._emit(t_us, LoadCommand(group, cap))]

    def recover(self, t_us: int) -> tuple[str, list[Envelope]]:
        """Ground ``MODE_RECOVER``. Returns ("" or the refusal reason, envelopes).

        Shed loads stay off: ground re-enables them with explicit load commands.
        """
        out = self.tick(t_us)
        blockers = self.recover_blockers()
        why = self.machine.rejection(Mode.NOMINAL, by_ground=True, breach_active=bool(blockers))
        if self.mode is Mode.BOOT:
            why = "self-test not complete"
        if why:
            return (f"{why}: {', '.join(blockers)}" if blockers else why), out
        assert self._t_us is not None
        out.append(self.machine.transition(Mode.NOMINAL, "ground MODE_RECOVER", self._t_us, by_ground=True))
        self.isolated.clear()
        self.faulted_groups.clear()
        for s in self._power.values():
            s.tripped = False
            s.over_since_us = None
        # a telecommand proves ground contact; the watchdog restarts from here
        self._heartbeat_us = self._t_us
        self.host_lost = False
        return "", out

    # ------------------------------------------------------------------ rules
    def _thermal(self, t: int, r: ThermalReading) -> list[Envelope]:
        red = self.limits.limit_c.get(r.node)
        if red is None:
            return []
        cfg = self.rules["thermal"]
        channel = f"thermal.{r.node}"
        if not math.isfinite(r.temp_c):
            return self._isolate_channel(t, channel, "non-finite reading")
        yellow = red - cfg["yellow_margin_c"]
        critical = cfg["critical_c"].get(r.node, red + cfg["critical_margin_c"])
        hyst = cfg["hysteresis_c"]
        s = self._nodes.setdefault(r.node, _NodeState())
        s.temp_c = r.temp_c
        out: list[Envelope] = []

        if r.temp_c >= yellow and not s.yellow:
            s.yellow = True
            out.append(self._event(t, "FDIR_LIMIT_YELLOW", Severity.MEDIUM, channel,
                                   f"{r.node} {r.temp_c:.1f} C above yellow limit", "L1",
                                   r.temp_c, yellow, "warn"))
        elif r.temp_c < yellow - hyst:
            s.yellow = False

        s.red_count = s.red_count + 1 if r.temp_c >= red else 0
        s.crit_count = s.crit_count + 1 if r.temp_c >= critical else 0
        if r.temp_c < red - hyst:
            s.red = False
        if r.temp_c < critical - hyst:
            s.critical = False

        n = cfg["debounce_samples"]
        if s.red_count >= n and not s.red:
            s.red = True
            out.append(self._event(t, "FDIR_LIMIT_RED", Severity.HIGH, channel,
                                   f"{r.node} {r.temp_c:.1f} C above red limit", "L2", r.temp_c, red, "shed"))
            out += self._go_safe(t, f"red limit on {r.node}")
        if s.crit_count >= n and not s.critical:
            s.critical = True
            out.append(self._event(t, "FDIR_LIMIT_RED", Severity.CRITICAL, channel,
                                   f"{r.node} {r.temp_c:.1f} C critical", "L2", r.temp_c, critical,
                                   "survival"))
            out += self._go_survival(t, f"critical temperature on {r.node}")
        return out

    def _power_check(self, t: int, r: PowerReading) -> list[Envelope]:
        group = r.channel
        if group not in self.commanded or not math.isfinite(r.power_w):
            return []
        cfg = self.rules["power"]
        s = self._power.setdefault(group, _PowerState())
        limit = self.commanded[group] + cfg["margin_w"]
        s.over = r.power_w > limit
        if not s.over:
            s.over_since_us = None
            return []
        if s.over_since_us is None:
            s.over_since_us = t
        if s.tripped or t - s.over_since_us < cfg["persist_s"] * 1e6:
            return []
        s.tripped = True
        channel = f"power.{group}"
        protected = group in cfg["protected_groups"]
        out = [self._event(t, "FDIR_OVERCURRENT", Severity.HIGH, channel,
                           f"{group} draws {r.power_w:.2f} W, commanded {self.commanded[group]:.2f} W",
                           "L2", r.power_w, limit, "safe" if protected else "shed")]
        if not protected:
            self.faulted_groups.add(group)
            out += self._shed(t, group, 0.0)
        return out + self._go_safe(t, f"overcurrent on {group}")

    def _isolate(self, t: int, ev: Event) -> list[Envelope]:
        if ev.level != "L0" or ev.code not in self.rules["isolation"]["codes"] or not ev.channel:
            return []
        return self._isolate_channel(t, ev.channel, ev.code)

    def _isolate_channel(self, t: int, channel: str, cause: str) -> list[Envelope]:
        """L1 isolation. Limit protection stays active on the channel (fail-safe)."""
        if channel in self.isolated:
            return []
        self.isolated.add(channel)
        out = [self._event(t, "FDIR_ISOLATE", Severity.MEDIUM, channel,
                           f"{channel} isolated ({cause})", "L1", 0.0, 0.0, "isolate")]
        if self.mode is Mode.NOMINAL:
            out.append(self.machine.transition(Mode.DEGRADED, f"isolated {channel}", t))
            out += self._apply_policy(t)
        return out

    # ---------------------------------------------------------------- actions
    def _go_safe(self, t: int, reason: str) -> list[Envelope]:
        if self.mode not in (Mode.NOMINAL, Mode.DEGRADED):
            return []
        return [self.machine.transition(Mode.SAFE, reason, t)] + self._apply_policy(t)

    def _go_survival(self, t: int, reason: str) -> list[Envelope]:
        out = self._go_safe(t, reason)
        if self.mode is not Mode.SAFE:
            return out
        return out + [self.machine.transition(Mode.SURVIVAL, reason, t)] + self._apply_policy(t)

    def _apply_policy(self, t: int) -> list[Envelope]:
        """Command every capped group down, whatever we believe its state to be."""
        out: list[Envelope] = []
        for group in sorted(self.limits.nominal_w):
            cap = self.policy.cap_w(self.mode, group)
            if math.isfinite(cap):
                out += self._shed(t, group, min(self.commanded[group], cap))
        return out

    def _shed(self, t: int, group: str, power_w: float) -> list[Envelope]:
        before = self.commanded[group]
        self.commanded[group] = power_w
        out = [self._emit(t, LoadCommand(group, power_w))]
        if power_w < before:
            out.append(self._event(t, "FDIR_LOAD_SHED", Severity.MEDIUM, f"power.{group}",
                                   f"{group} {before:.2f} W -> {power_w:.2f} W", "L2",
                                   before, power_w, "shed"))
        return out

    # ----------------------------------------------------------------- events
    def _blocked(self, t: int, channel: str, value: float, limit: float, action: str) -> Envelope:
        return self._event(t, "FDIR_CMD_BLOCKED", Severity.LOW, channel,
                           f"load command {value:.2f} W on {channel} {action} in {self.mode.value}",
                           "L2", value, limit, action)

    def _event(self, t: int, code: str, severity: Severity, channel: str, message: str, level: str,
               value: float, limit: float, action: str) -> Envelope:
        data = {"channel": channel, "value": float(value), "limit": float(limit), "action": action}
        return self._emit(t, Event(code, severity, "fdir", channel, message, level, data))
