"""Onboard (firmware-equivalent) fault supervisor, FDIR level L2.

It acts only on raw readings, load commands and the host heartbeat, and runs its own
L0 plausibility checks (range, rate, stuck, non-finite) on every thermal source, so it
keeps working with the ground segment disconnected. L0 events from outside (the ground
anomaly engine) are accepted as advisory (``isolation.accept_external_l0``). All timing
comes from message time.

Thermal limits are checked per (node, source): a red or critical breach that persists on
ANY non-isolated source trips (fail-safe), so readings of two sources never reset each
other. A node whose every source is isolated is "blind": the loads that heat it are shed
and held off (or the supervisor goes SAFE for ``isolation.safe_nodes``).

The supervisor is the single authority over loads: actuators and plant models must
apply only the ``LoadCommand`` envelopes it emits (``source_id == SOURCE_ID``).
Every other ``LoadCommand`` is a request that it forwards, clamps or blocks. Requests that
do not come through the telecommand service (``authorised=False``) may not switch heaters
on or exceed the non-hazardous load limit: those need TC arm/execute.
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
_SRC_SEP = "@"   # isolated-channel key of one source: "thermal.<node>@<source_id>"


@dataclass
class _SrcState:
    """Limit and plausibility state of one thermal source on one node."""
    last_c: float = math.nan
    last_us: int | None = None
    red_since_us: int | None = None
    crit_since_us: int | None = None
    yellow: bool = False
    red: bool = False
    critical: bool = False
    const_c: float = math.nan
    const_since_us: int | None = None
    const_n: int = 0


@dataclass
class _PowerState:
    over_since_us: int | None = None
    tripped: bool = False
    over: bool = False


class Supervisor(Stage):
    """Limit monitor, plausibility checker, telemetry watchdog, load shedder and mode owner."""

    def __init__(self, limits: SpacecraftLimits, rules: dict[str, Any], policy: LoadPolicy,
                 kind: SourceKind = SourceKind.SIM, self_test_ok: bool = True) -> None:
        self.limits = limits
        self.rules = rules
        # non-switchable groups (``switchable: false`` in the thermal config) are never capped
        self.policy = policy.with_fixed(policy.fixed | limits.fixed_groups)
        self.kind = kind
        self.self_test_ok = self_test_ok
        th = rules["thermal"]
        yellow_margin = float(th["yellow_margin_c"])
        for node, red in limits.limit_c.items():
            yellow = red - yellow_margin
            if not (yellow < red):
                raise ValueError(f"thermal limit for {node!r}: yellow_c ({yellow}) >= red_c ({red})")
            crit = self._critical_limit(node, red)
            if not (crit > red):
                raise ValueError(f"thermal limit for {node!r}: critical_c ({crit}) <= red_c ({red})")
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
        # Power-up state = BOOT caps: heaters and other capped loads start OFF. Start-up loads
        # are switched on explicitly (authorised command_load) once the self-test has passed.
        self.commanded: dict[str, float] = {
            g: min(w, self.policy.cap_w(Mode.BOOT, g)) for g, w in self.limits.nominal_w.items()}
        # "thermal.<node>" = node has no trusted source (blind) or "power.<g>" isolated;
        # "thermal.<node>@<source>" = that one source is isolated.
        self.isolated: set[str] = set()
        self.faulted_groups: set[str] = set()
        self.blind: set[str] = set()
        self._src: dict[str, dict[str, _SrcState]] = {}
        self._power: dict[str, _PowerState] = {}
        self._t_us: int | None = None
        self._heartbeat_us: int | None = None
        self.host_lost = False

    # ---------------------------------------------------------------- config
    def _cfg(self, section: str, key: str, default: Any) -> Any:
        return (self.rules.get(section) or {}).get(key, default)

    def _protected(self) -> set[str]:
        """Groups never switched off by FDIR: ``power.protected_groups`` + non-switchable groups."""
        return set(self.rules["power"]["protected_groups"]) | self.limits.fixed_groups

    # ---------------------------------------------------------------- queries
    @property
    def mode(self) -> Mode:
        return self.machine.mode

    def _valid(self, node: str) -> dict[str, _SrcState]:
        """Sources of ``node`` that are not isolated."""
        return {s: st for s, st in self._src.get(node, {}).items()
                if f"thermal.{node}{_SRC_SEP}{s}" not in self.isolated}

    def _critical_limit(self, node: str, red: float) -> float:
        """Critical temperature limit: node-level override, else rules override, else red + margin."""
        if node in self.limits.critical_c:
            return float(self.limits.critical_c[node])
        th = self.rules["thermal"]
        crit_over = th.get("critical_c") or {}
        if node in crit_over:
            return float(crit_over[node])
        return red + float(th["critical_margin_c"])

    def hot_nodes(self) -> list[str]:
        """Nodes where a trusted source is at or above red (or not yet back below hysteresis)."""
        return sorted(n for n in self._src if n in self.limits.limit_c
                      and any(st.red or st.critical or st.last_c >= self.limits.limit_c[n]
                              for st in self._valid(n).values()))

    def blind_nodes(self) -> list[str]:
        """Nodes with no trusted temperature source (their heating loads are held off)."""
        return sorted(self.blind)

    def recover_blockers(self) -> list[str]:
        """Active limit breaches that forbid ``MODE_RECOVER``."""
        out = [f"thermal.{n}" for n in self.hot_nodes()]
        out += [f"power.{g}" for g, s in sorted(self._power.items()) if s.over]
        return out

    def heating_groups(self, node: str) -> list[str]:
        """Load groups that dissipate heat in ``node`` (spacecraft ``power.groups.<g>.nodes``)."""
        return sorted(g for g, nodes in self.limits.group_nodes.items() if node in nodes)

    def load_interlock(self, group: str, power_w: float, authorised: bool = True) -> str:
        """Why raising ``group`` to ``power_w`` is refused ("" = allowed by the interlocks).

        Mode caps are applied separately (clamp/block). ``authorised=False`` adds the checks
        for requests that bypass the telecommand service (no arm/execute).
        """
        if power_w <= self.commanded.get(group, 0.0):
            return ""   # a reduction is always allowed (mode caps still apply)
        if group in self.faulted_groups:
            return f"{group} is switched off after a fault"
        nodes = set(self.limits.group_nodes.get(group, ()))
        hot = nodes & set(self.hot_nodes())
        if hot:
            return f"red limit on {', '.join(sorted(hot))}"
        blind = nodes & self.blind
        if blind:
            return f"no valid temperature source on {', '.join(sorted(blind))}"
        if not authorised:
            cmd = self.rules.get("commands") or {}
            if power_w > float(cmd.get("max_load_w", 10.0)):
                return f"above max load {float(cmd.get('max_load_w', 10.0)):.2f} W"
            if group in cmd.get("heater_groups", ()):
                return "heater commands need the telecommand service (arm/execute)"
            factor = float(cmd.get("hazard_load_factor", 1.5))
            if power_w > self.limits.nominal_w[group] * factor:
                return "hazardous load needs the telecommand service (arm/execute)"
        return ""

    # ----------------------------------------------------------------- inputs
    def process(self, env: Envelope) -> list[Envelope]:
        if env.source_id == SOURCE_ID:
            return []
        p = env.payload
        out = self.tick(env.t_aligned_us)
        t = self._t_us
        assert t is not None
        if isinstance(p, ThermalReading):
            out += self._thermal(t, p, env.source_id)
        elif isinstance(p, PowerReading):
            out += self._power_check(t, p)
        elif isinstance(p, LoadCommand):
            out += self.command_load(p.group, p.power_w, t)[1]
        elif isinstance(p, Housekeeping):
            if self.rules["heartbeat"]["param"] in p.params:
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
            if self.mode is Mode.BOOT:   # power-up: command the BOOT caps (heaters off) explicitly
                out += self._apply_policy(t)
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
        """Leave BOOT: NOMINAL on success, SURVIVAL on failure.

        Faults latched while still in BOOT are acted on here: critical temperature ->
        SURVIVAL (via SAFE); red limit, host lost or a blind safe node -> SAFE.
        """
        if self.mode is not Mode.BOOT:
            return []
        to = Mode.NOMINAL if ok else Mode.SURVIVAL
        out = [self.machine.transition(to, f"self-test {'ok' if ok else 'fail'}", t_us)]
        if not ok:
            return out + self._apply_policy(t_us)
        crit = [n for n in sorted(self._src) if any(st.critical for st in self._valid(n).values())]
        if crit:
            return out + self._go_survival(t_us, f"critical temperature on {', '.join(crit)} during BOOT")
        safe_blind = self.blind & set(self._cfg("isolation", "safe_nodes", ()))
        if self.host_lost or self.hot_nodes() or safe_blind:
            out += self._go_safe(t_us, "fault present at end of self-test")
        elif self.isolated:
            out.append(self.machine.transition(Mode.DEGRADED, "channel isolated during BOOT", t_us))
            out += self._apply_policy(t_us)
        return out

    def command_load(self, group: str, power_w: float, t_us: int,
                     authorised: bool = False) -> tuple[bool, list[Envelope]]:
        """Handle a load request. Returns (accepted unchanged, envelopes).

        ``authorised=True`` is the path of the telecommand service, which has already done
        arm/execute and its own validation. Without it (raw ``LoadCommand`` envelopes,
        start-up loads) heater increases and loads above ``nominal_w * hazard_load_factor``
        or ``max_load_w`` are blocked. Fault, red-limit and blind-node interlocks and the
        mode caps apply to both.
        """
        channel = f"power.{group}"
        if group not in self.limits.nominal_w or not math.isfinite(power_w) or power_w < 0:
            return False, [self._blocked(t_us, channel, power_w, 0.0, "rejected")]
        if group in self.limits.fixed_groups and power_w != self.commanded[group]:
            return False, [self._blocked(t_us, channel, power_w, self.commanded[group], "rejected")]
        why = self.load_interlock(group, power_w, authorised)
        if why:
            return False, [self._blocked(t_us, channel, power_w, self.commanded[group], "blocked", why)]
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
        Isolations are cleared, but the plausibility detectors keep their state, so a
        sensor that is still bad is isolated again on its next sample.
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
        self.blind.clear()
        self.faulted_groups.clear()
        for s in self._power.values():
            s.tripped = False
            s.over_since_us = None
        # a telecommand proves ground contact; the watchdog restarts from here
        self._heartbeat_us = self._t_us
        self.host_lost = False
        return "", out

    # ------------------------------------------------------------------ rules
    def _plausibility(self, t: int, st: _SrcState, v: float) -> str:
        """Onboard L0 checks on one sample; returns the failure cause or ""."""
        if not math.isfinite(v):
            return "non-finite reading"
        lo, hi = self._cfg("plausibility", "range_c", (-100.0, 150.0))
        cause = ""
        in_range = lo <= v <= hi
        if not in_range:
            cause = f"PLAUS_RANGE {v:.1f} C outside [{lo:g}, {hi:g}]"
        max_rate = float(self._cfg("plausibility", "max_rate_c_per_s", 10.0))
        if not cause and st.last_us is not None and t > st.last_us and math.isfinite(st.last_c):
            rate = abs(v - st.last_c) / ((t - st.last_us) / 1e6)
            if rate > max_rate:
                cause = f"PLAUS_RATE {rate:.1f} C/s > {max_rate:g}"
        eps = float(self._cfg("plausibility", "stuck_eps_c", 0.0))
        if not in_range:
            pass   # an out-of-range sample neither counts towards nor resets a stuck run
        elif st.const_since_us is None or not abs(v - st.const_c) <= eps:
            st.const_c, st.const_since_us, st.const_n = v, t, 1
        else:
            st.const_n += 1
        stuck_s = float(self._cfg("plausibility", "stuck_s", 30.0))
        if (not cause and t - st.const_since_us >= stuck_s * 1e6
                and st.const_n >= int(self._cfg("plausibility", "stuck_min_samples", 10))):
            cause = f"PLAUS_STUCK {v:.2f} C for {(t - st.const_since_us) / 1e6:.0f} s"
        return cause

    def _thermal(self, t: int, r: ThermalReading, source: str = "") -> list[Envelope]:
        red = self.limits.limit_c.get(r.node)
        if red is None:
            return []
        cfg = self.rules["thermal"]
        channel = f"thermal.{r.node}"
        st = self._src.setdefault(r.node, {}).setdefault(source, _SrcState())
        out: list[Envelope] = []
        v = float(r.temp_c)
        prev_us = st.last_us
        cause = self._plausibility(t, st, v)
        # an out-of-range sample is not a reference for the next rate check (it would make the
        # first good sample after recovery look like a jump) nor a temperature for hot_nodes()
        if math.isfinite(v) and not cause.startswith("PLAUS_RANGE"):
            st.last_c, st.last_us = v, t
        if cause:
            out += self._isolate_source(t, r.node, source, cause)
        if f"{channel}{_SRC_SEP}{source}" in self.isolated:
            return out   # an untrusted source never drives limits (another source still can)

        yellow = red - cfg["yellow_margin_c"]
        critical = self._critical_limit(r.node, red)
        hyst = cfg["hysteresis_c"]
        if v >= yellow and not st.yellow:
            st.yellow = True
            out.append(self._event(t, "FDIR_LIMIT_YELLOW", Severity.MEDIUM, channel,
                                   f"{r.node} {v:.1f} C above yellow limit ({source or 'unknown source'})",
                                   "L1", v, yellow, "warn"))
        elif v < yellow - hyst:
            st.yellow = False

        st.red_since_us = (t if st.red_since_us is None else st.red_since_us) if v >= red else None
        st.crit_since_us = (t if st.crit_since_us is None else st.crit_since_us) if v >= critical else None
        if v < red - hyst:
            st.red = False
        if v < critical - hyst:
            st.critical = False

        # a breach sample stands for the interval since this source's previous sample
        period = math.inf if prev_us is None else t - prev_us
        persist = float(cfg.get("persist_s", 0.5)) * 1e6

        def persisted(since: int | None) -> bool:
            return since is not None and (t - since) + period >= persist

        if persisted(st.red_since_us) and not st.red:
            node_was_red = any(x.red for x in self._valid(r.node).values())
            st.red = True
            if not node_was_red:
                out.append(self._event(t, "FDIR_LIMIT_RED", Severity.HIGH, channel,
                                       f"{r.node} {v:.1f} C above red limit ({source or 'unknown source'})",
                                       "L2", v, red, "shed"))
            out += self._go_safe(t, f"red limit on {r.node}")
        if persisted(st.crit_since_us) and not st.critical:
            node_was_crit = any(x.critical for x in self._valid(r.node).values())
            st.critical = True
            if not node_was_crit:
                out.append(self._event(t, "FDIR_LIMIT_RED", Severity.CRITICAL, channel,
                                       f"{r.node} {v:.1f} C critical ({source or 'unknown source'})",
                                       "L2", v, critical, "survival"))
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
        protected = group in self._protected()
        out = [self._event(t, "FDIR_OVERCURRENT", Severity.HIGH, channel,
                           f"{group} draws {r.power_w:.2f} W, commanded {self.commanded[group]:.2f} W",
                           "L2", r.power_w, limit, "safe" if protected else "shed")]
        if not protected:
            self.faulted_groups.add(group)
            out += self._shed(t, group, 0.0)
        return out + self._go_safe(t, f"overcurrent on {group}")

    def _isolate(self, t: int, ev: Event) -> list[Envelope]:
        """External (ground, advisory) L0 event."""
        if ev.level != "L0" or ev.code not in self.rules["isolation"]["codes"] or not ev.channel:
            return []
        if not self._cfg("isolation", "accept_external_l0", True):
            return []
        cause = f"{ev.code} (external)"
        node = ev.channel.split(".", 1)[1] if ev.channel.startswith("thermal.") else ""
        if node in self.limits.limit_c:
            src = (ev.data or {}).get("source_id") or (ev.data or {}).get("source")
            if src:
                self._src.setdefault(node, {}).setdefault(str(src), _SrcState())
                return self._isolate_source(t, node, str(src), cause)
            return self._go_blind(t, node, cause)
        return self._isolate_channel(t, ev.channel, cause)

    def _isolate_channel(self, t: int, channel: str, cause: str) -> list[Envelope]:
        """L1 isolation of a non-thermal channel. Limit protection stays active on it (fail-safe)."""
        if channel in self.isolated:
            return []
        self.isolated.add(channel)
        out = [self._event(t, "FDIR_ISOLATE", Severity.MEDIUM, channel,
                           f"{channel} isolated ({cause})", "L1", 0.0, 0.0, "isolate")]
        return out + self._degrade(t, f"isolated {channel}")

    def _isolate_source(self, t: int, node: str, source: str, cause: str) -> list[Envelope]:
        """L1 isolation of one thermal source; the node goes blind if no trusted source is left."""
        key = f"thermal.{node}{_SRC_SEP}{source}"
        if key in self.isolated:
            return []
        self.isolated.add(key)
        st = self._src[node][source]
        st.red_since_us = st.crit_since_us = None
        st.red = st.critical = st.yellow = False
        if not self._valid(node):
            return self._go_blind(t, node, f"{source}: {cause}")
        out = [self._event(t, "FDIR_ISOLATE", Severity.MEDIUM, f"thermal.{node}",
                           f"{source} on {node} isolated ({cause}); other sources still valid",
                           "L1", 0.0, 0.0, "isolate")]
        return out + self._degrade(t, f"isolated {key}")

    def _go_blind(self, t: int, node: str, cause: str) -> list[Envelope]:
        """No trusted temperature on ``node``: shed what heats it, or SAFE for a safe node."""
        channel = f"thermal.{node}"
        if node in self.blind:
            return []
        self.blind.add(node)
        self.isolated.add(channel)
        if node in self._cfg("isolation", "safe_nodes", ()):
            out = [self._event(t, "FDIR_ISOLATE", Severity.HIGH, channel,
                               f"{channel} isolated ({cause}); no valid source on a critical node",
                               "L1", 0.0, 0.0, "safe")]
            return out + self._go_safe(t, f"no valid temperature on {node}")
        protected = self._protected()
        groups = [g for g in self.heating_groups(node) if g not in protected]
        kept = [g for g in self.heating_groups(node) if g in protected]
        msg = f"{channel} isolated ({cause}); no valid source: shed {', '.join(groups) or 'nothing'}"
        if kept:
            msg += f" (protected, kept on: {', '.join(kept)})"
        out = [self._event(t, "FDIR_ISOLATE", Severity.MEDIUM, channel, msg, "L1", 0.0, 0.0, "shed")]
        for g in groups:
            out += self._shed(t, g, 0.0)
        return out + self._degrade(t, f"isolated {channel}")

    # ---------------------------------------------------------------- actions
    def _degrade(self, t: int, reason: str) -> list[Envelope]:
        if self.mode is not Mode.NOMINAL:
            return []
        return [self.machine.transition(Mode.DEGRADED, reason, t)] + self._apply_policy(t)

    def _go_safe(self, t: int, reason: str) -> list[Envelope]:
        if self.mode not in (Mode.NOMINAL, Mode.DEGRADED):
            return []
        return [self.machine.transition(Mode.SAFE, reason, t)] + self._apply_policy(t)

    def _go_survival(self, t: int, reason: str) -> list[Envelope]:
        if self.mode is Mode.BOOT:   # BOOT -> SURVIVAL is legal; do not wait for the self-test
            return [self.machine.transition(Mode.SURVIVAL, reason, t)] + self._apply_policy(t)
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
    def _blocked(self, t: int, channel: str, value: float, limit: float, action: str,
                 reason: str = "") -> Envelope:
        msg = f"load command {value:.2f} W on {channel} {action} in {self.mode.value}"
        return self._event(t, "FDIR_CMD_BLOCKED", Severity.LOW, channel,
                           f"{msg}: {reason}" if reason else msg, "L2", value, limit, action)

    def _event(self, t: int, code: str, severity: Severity, channel: str, message: str, level: str,
               value: float, limit: float, action: str) -> Envelope:
        data = {"channel": channel, "value": float(value), "limit": float(limit), "action": action}
        return self._emit(t, Event(code, severity, "fdir", channel, message, level, data))
