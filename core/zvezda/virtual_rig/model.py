"""The emulated node without any transport: truth physics, sensors, supervisor, TC handling.

Two time bases: ``t_us`` is true time since boot (drives the physics, 100 ms steps); every
stamp that leaves the node, and everything the onboard supervisor sees, is device time from
:class:`DeviceClock`. All methods return ``(channel, Envelope)`` pairs to publish.

The supervisor is the Python reference (the C firmware makes the same decisions), configured from
``config/thermal/lab_rig.yaml`` and ``config/fdir``. Heaters follow only its ``LoadCommand``
outputs, gated by the ARM switch and the thermal fuse.
"""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import replace
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from zvezda.fdir import Supervisor
from zvezda.hw import wire
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    PowerReading,
    Severity,
    SourceKind,
    TcReport,
    ThermalReading,
)
from zvezda.sim.plant import FAULT_NAMES, REPO_ROOT, STEP_US, Plant

DEFAULT_CONFIG = REPO_ROOT / "config" / "hw" / "virtual_rig.yaml"
#: Faults only the rig has (the others are :data:`zvezda.sim.plant.FAULT_NAMES`).
RIG_FAULTS = ("heater_stuck_on", "wifi_dropout", "probe_crc")
HK_PERIOD_US = 1_000_000
HEATER_FRESH_US = 3_000_000      # as ZV_APP_FRESH_US in the firmware

Out = list[tuple[str, Envelope]]


def load_config(path: str | Path = DEFAULT_CONFIG) -> dict[str, Any]:
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


class DeviceClock:
    """Free-running node clock: offset + rate error + stamping jitter.

    Stamps are a function of the true time read, not of the call order: a sensor sample stamped just
    after a sync reply must keep its (slightly earlier) sample time.
    """

    def __init__(self, offset_us: float = 0.0, drift_ppm: float = 0.0, jitter_us: float = 0.0,
                 seed: int = 0) -> None:
        self.offset_us = float(offset_us)
        self.drift_ppm = float(drift_ppm)
        self.jitter_us = float(jitter_us)
        self._rng = np.random.default_rng([seed, 0xC10C])

    def ideal(self, t_us: float) -> float:
        """Device time at true time ``t_us`` without jitter."""
        return self.offset_us + t_us * (1.0 + self.drift_ppm * 1e-6)

    def read(self, t_us: float) -> int:
        noise = self.jitter_us * float(self._rng.standard_normal()) if self.jitter_us else 0.0
        return max(0, int(self.ideal(t_us) + noise))


class RigModel:
    """The node. Not thread-safe: the caller serialises calls (see :class:`~.node.VirtualRig`)."""

    def __init__(self, cfg: Mapping[str, Any] | None = None, seed: int = 1) -> None:
        self.cfg = dict(cfg or load_config())
        self.node = str(self.cfg["node"])
        self.seed = int(seed)
        thermal = Path(self.cfg["thermal"])
        thermal = thermal if thermal.is_absolute() else REPO_ROOT / thermal
        probes, power = self.cfg["probes"], self.cfg["power"]
        self.plant = Plant(self.seed, thermal, plant_config={
            "perturbation": self.cfg.get("perturbation") or {},
            "spin_up": {"orbits": 0},          # boots at room temperature
            "sensors": {"probe": probes, "power": power, "ir_array": {"nodes": []}},
        })
        self.probe_nodes = set(probes["nodes"])
        self.power_groups = set(power["groups"])
        self.crc_prob = float(probes.get("crc_fail_prob", 0.0))
        self.crc_persist = int(probes.get("crc_fail_persist", 3))
        self.clock = DeviceClock(seed=self.seed, **(self.cfg.get("clock") or {}))
        self.supervisor = Supervisor.from_config(thermal, kind=SourceKind.HW)
        self.heater_groups = set(self.supervisor.rules["commands"]["heater_groups"])
        self.arm_switch = bool(self.cfg.get("arm_switch", False))
        self.fuse_c = float(self.cfg.get("thermal_fuse_c", math.inf))
        self.fuse_blown = False
        self.stuck_heater_w: float | None = None
        self.heater_max_w = float(self.cfg.get("heater_max_w", math.inf))
        self.heated_nodes = {n for g in self.heater_groups for n in self.supervisor.limits.group_nodes.get(g, ())}
        self._probe_ok_us: dict[str, int] = {}
        self.dropout_until_us: int | None = None
        self._crc_forced: set[str] = set()
        self._crc_run: dict[str, int] = {}
        self._rng = np.random.default_rng([self.seed, 0x819])
        self._seq: dict[str, int] = {}
        self.t_us = 0
        self.sync_offset_us: float | None = None
        self._booted = False
        self.pending: Out = []        # publications caused outside step() (switch changes)

    # ------------------------------------------------------------ helpers
    def _env(self, source: str, t_dev: int, payload: Any, seq: int | None = None) -> Envelope:
        if seq is None:
            seq = self._seq[source] = self._seq.get(source, -1) + 1
        return Envelope(source, SourceKind.HW, seq, t_dev, payload, t_sample_device_us=t_dev)

    def _from_supervisor(self, envs: list[Envelope]) -> Out:
        out: Out = []
        for e in envs:
            if isinstance(e.payload, LoadCommand):
                self.plant.on_envelope(e)
            out.append(("tm", replace(e, t_sample_device_us=e.t_aligned_us)))
        if envs:
            self._apply_heaters()
        return out

    def heater_w(self, group: str = "heater_1") -> float:
        """What the firmware drives: the supervisor command, 0 with ARM off or a stale heated probe."""
        t = self.clock.ideal(self.t_us)
        fresh = all(n in self._probe_ok_us and t - self._probe_ok_us[n] <= HEATER_FRESH_US
                    for n in self.heated_nodes)
        if not (self.arm_switch and fresh):
            return 0.0
        return min(max(0.0, self.supervisor.commanded.get(group, 0.0)), self.heater_max_w)

    def _apply_heaters(self) -> None:
        """Gate the commanded heater power into what the hardware really draws."""
        for g in self.heater_groups & set(self.plant.power.groups):
            w = self.heater_w(g)
            if self.stuck_heater_w is not None:      # shorted MOSFET: ignores command and ARM gate
                w = self.stuck_heater_w
            if self.fuse_blown:
                w = 0.0
            if abs(self.plant.applied.get(g, 0.0) - w) > 1e-12:
                self.plant.applied[g] = w
                self.plant._dirty = True

    @property
    def dropout(self) -> bool:
        """Wi-Fi is down: nothing is sent or received (sequence counts keep running)."""
        return self.dropout_until_us is not None and self.t_us < self.dropout_until_us

    # ------------------------------------------------------------ boot / step
    def boot(self) -> Out:
        t = self.clock.read(0)
        self._booted = True
        out = self.supervisor.tick(t)
        for g, w in sorted(self.supervisor.limits.nominal_w.items()):
            out += self.supervisor.command_load(g, w, t, authorised=True)[1]
        return self._from_supervisor(out)

    def step(self) -> Out:
        """Advance true time by 100 ms."""
        out = [] if self._booted else self.boot()
        out += self.pending
        self.pending = []
        self.t_us += STEP_US
        sensors = self.plant.step(self.t_us)
        truth = self.plant.truth_c()
        if not self.fuse_blown and any(truth[n] >= self.fuse_c for g in self.heater_groups
                                       for n in self.supervisor.limits.group_nodes.get(g, ())):
            self.fuse_blown = True
            self._apply_heaters()
        t = self.clock.read(self.t_us)
        out += self._from_supervisor(self.supervisor.tick(t))
        for s in sensors:
            out += self._sensor(s, t)
        self._apply_heaters()
        if self.t_us % HK_PERIOD_US == 0:
            out.append(("tm", self._housekeeping(t)))
        return [] if self.dropout else out

    def _sensor(self, s: Envelope, t_dev: int) -> Out:
        p = s.payload
        to_supervisor = True
        if isinstance(p, ThermalReading):
            if p.node not in self.probe_nodes:
                return []
            source = wire.PROBE_SOURCE_FMT.format(node=p.node)
            failed = p.node in self._crc_forced or (self.crc_prob > 0 and self._rng.random() < self.crc_prob)
            run = self._crc_run[p.node] = self._crc_run.get(p.node, 0) + 1 if failed else 0
            if failed:
                p = ThermalReading(p.node, math.nan)
                to_supervisor = run >= self.crc_persist
                self._probe_ok_us.pop(p.node, None)
            else:
                self._probe_ok_us[p.node] = t_dev
        elif isinstance(p, PowerReading):
            if p.channel not in self.power_groups:
                return []
            source = wire.POWER_SOURCE_FMT.format(group=p.channel)
        else:
            return []      # sim.truth: a real node cannot know it
        env = self._env(source, t_dev, p, seq=s.seq)
        out: Out = [("tm", env)]
        if to_supervisor:
            out += self._from_supervisor(self.supervisor.process(env))
        return out

    def _housekeeping(self, t_dev: int) -> Envelope:
        params = {"mode": wire.mode_code(self.supervisor.mode), "arm_switch": float(self.arm_switch),
                  "wifi_rssi": -55.0 + round(3.0 * float(self._rng.standard_normal())), "heap": 180_000.0,
                  "uptime_s": self.t_us // 1_000_000, "heater_w": self.heater_w()}
        if self.sync_offset_us is not None:
            params["sync_offset_us"] = self.sync_offset_us
        return self._env(wire.NODE_SOURCE_FMT.format(node=self.node), t_dev,
                         Housekeeping({k: float(v) for k, v in params.items()}))

    # ------------------------------------------------------------ telecommands
    def sync_reply(self, request: Envelope, t_rx_us: float, t_tx_us: float) -> Out:
        """Answer ``time_sync_req`` (true receive / send times are converted to device stamps)."""
        if self.dropout:
            return []
        t_ground = request.payload.params[wire.SYNC_REQ_KEY]
        rx, tx = self.clock.read(t_rx_us), self.clock.read(t_tx_us)
        self.sync_offset_us = rx - t_ground      # as the firmware: includes the one-way latency
        reply = Housekeeping({"t_ground_us": t_ground, "t_dev_rx_us": float(rx), "t_dev_tx_us": float(tx)})
        return [("sync", self._env(wire.NODE_SOURCE_FMT.format(node=self.node), tx, reply))]

    def handle_tc(self, env: Envelope) -> Out:
        """One telecommand (not a sync request), at the current device time."""
        if self.dropout:
            return []
        out = [] if self._booted else self.boot()
        t = self.clock.read(self.t_us)
        p = env.payload
        if isinstance(p, LoadCommand):
            return out + self._tc_load(env.seq, p, t)
        if not isinstance(p, Housekeeping):
            return out
        for key, value in p.params.items():
            if key == wire.HEARTBEAT_KEY:
                hb = Envelope(env.source_id, SourceKind.GROUND, env.seq, t, Housekeeping({key: value}))
                out += self._from_supervisor(self.supervisor.process(hb))
            elif key == wire.RECOVER_KEY:
                why, envs = self.supervisor.recover(t)
                out += self._from_supervisor(envs)
                if why:
                    out.append(self._report(t, env.seq, "REJECTED", f"recover refused: {why}"))
                else:
                    out += [self._report(t, env.seq, s, "MODE_RECOVER") for s in ("ACCEPTED", "COMPLETED")]
            elif key.startswith((wire.FAULT_INJECT_PREFIX, wire.FAULT_CLEAR_PREFIX)):
                inject = key.startswith(wire.FAULT_INJECT_PREFIX)
                rest = key.split(".", 1)[1]
                fault, _, target = rest.partition(".")
                why = self.inject(fault, target, value) if inject else self.clear(fault)
                out.append(self._report(t, env.seq, "FAILED" if why else "COMPLETED", why or fault))
        return out

    def _report(self, t: int, tc_id: int, stage: str, detail: str = "") -> tuple[str, Envelope]:
        return ("tc_ack", self._env(wire.NODE_TC_SOURCE, t, TcReport(tc_id, stage, detail)))

    def _tc_load(self, tc_id: int, cmd: LoadCommand, t: int) -> Out:
        nominal = self.supervisor.limits.nominal_w
        if cmd.group not in nominal or not math.isfinite(cmd.power_w) or cmd.power_w < 0:
            return [self._report(t, tc_id, "REJECTED", f"bad load command for {cmd.group!r}")]
        heater = cmd.group in self.heater_groups
        if heater and cmd.power_w > self.heater_max_w:
            return [self._report(t, tc_id, "REJECTED", "above heater maximum")]
        if (not self.arm_switch and cmd.power_w > 0
                and (heater or cmd.power_w > self.supervisor.commanded[cmd.group])):
            return [self._report(t, tc_id, "REJECTED", "physical arm switch is off")]
        out = [self._report(t, tc_id, "ACCEPTED", "SET_LOAD")]
        ok, envs = self.supervisor.command_load(cmd.group, cmd.power_w, t, authorised=True)
        out += self._from_supervisor(envs)
        out.append(self._report(t, tc_id, "COMPLETED" if ok else "FAILED",
                                "SET_LOAD" if ok else "blocked or clamped by FDIR"))
        return out

    # ------------------------------------------------------------ switches and faults
    def set_arm(self, on: bool) -> Out:
        """Move the ARM switch. Off also zeroes the heater command, so re-arming never resumes heating."""
        self.arm_switch = bool(on)
        out: Out = []
        if not on and self._booted:
            t = self.clock.read(self.t_us)
            for g in sorted(self.heater_groups):
                if self.supervisor.commanded.get(g, 0.0) > 0.0:
                    out += self._from_supervisor(self.supervisor.command_load(g, 0.0, t, authorised=True)[1])
        self._apply_heaters()
        return out

    def inject(self, fault: str, target: str = "", magnitude: float = 0.0) -> str:
        """Switch a fault on; returns "" or why it is unknown.

        ``heater_stuck_on`` magnitude = watts; ``wifi_dropout`` magnitude = seconds (0 = 10 s);
        ``probe_crc`` target = node; ``arm_switch`` magnitude 0/1; others as in the SIM plant
        (``sensor_stuck``, ``heatsink_degraded``, ``parasitic_load``, ...).
        """
        if fault == "heater_stuck_on":
            self.stuck_heater_w = max(0.0, float(magnitude))
            self._apply_heaters()
        elif fault == "wifi_dropout":
            self.dropout_until_us = self.t_us + round((magnitude or 10.0) * 1e6)
        elif fault == "probe_crc":
            self._crc_forced.add(target)
        elif fault == "arm_switch":
            self.pending += self.set_arm(magnitude >= 0.5)
        elif fault in FAULT_NAMES:
            self.plant.on_event(self.t_us, Event("FAULT_INJECTED", Severity.INFO, "fdir", "", fault, "",
                                                 {"fault": fault, "target": target, "magnitude": magnitude}))
        else:
            return f"unknown fault {fault!r}"
        return ""

    def clear(self, fault: str = "all") -> str:
        everything = fault in ("all", "*")
        if not everything and fault not in (*FAULT_NAMES, *RIG_FAULTS):
            return f"unknown fault {fault!r}"
        if everything or fault == "heater_stuck_on":
            self.stuck_heater_w = None
            self._apply_heaters()
        if everything or fault == "wifi_dropout":
            self.dropout_until_us = None
        if everything or fault == "probe_crc":
            self._crc_forced.clear()
        self.plant.on_event(self.t_us, Event("FAULT_CLEARED", Severity.INFO, "fdir", "", fault, "",
                                             {"fault": fault}))
        return ""
