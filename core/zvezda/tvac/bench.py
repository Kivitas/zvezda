"""In-process virtual bench: the virtual rig node wired straight to the HIL ground TC path (no MQTT).

What runs is exactly what runs live, minus the broker and the clock-sync estimate:

* node: :class:`zvezda.virtual_rig.RigModel` (perturbed truth plant, sensors, onboard supervisor,
  ARM switch, thermal fuse, telecommand checks),
* ground: :class:`~zvezda.hw.ground.SupervisorMirror` + :class:`~zvezda.hw.ground.GroundTcService`
  (arm/execute + interlocks; every TC goes through them) and optionally :class:`~zvezda.hw.ground.HilGround`
  (lab twin -> anomaly -> correlator -> autopsy), built from a calibrated config if given,
* the ground sends the 1 Hz heartbeat; time alignment is ideal (``t_aligned_us`` = true time on the
  ground timeline), so twin-tracking numbers are not polluted by sync error.

Use it for calibration runs (:meth:`run_tcs`), TVAC-lite (:mod:`zvezda.tvac.runner`) and tests.
"""
from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.calib.excitation import TimedTc
from zvezda.hw import wire
from zvezda.hw.clock import T_ORIGIN_US
from zvezda.hw.ground import LAB_YAML, GroundTcService, HilGround, SupervisorMirror
from zvezda.messages import Envelope, Event, Mode, Residual, TcReport, ThermalReading
from zvezda.sim.plant import STEP_US
from zvezda.virtual_rig import RigModel, load_config

#: Payload types kept in memory for calibration (what a recording of the node's telemetry holds).
KEEP_TYPES = ("thermal", "power", "load_cmd", "housekeeping", "mode", "event", "tc_report")
ANOMALY_CODES = ("ANOM_CUSUM", "ANOM_EWMA")


class _Clock:
    def __init__(self, bench: VirtualBench) -> None:
        self._bench = bench

    def now_us(self) -> int:
        return self._bench.t_us


@dataclass
class TrackLog:
    """Twin residuals (measured - twin) of the primary probes, per node: lists of (t_s, measured, residual)."""
    rows: dict[str, list[tuple[float, float, float]]] = field(default_factory=dict)

    def add(self, node: str, t_s: float, meas: float, res: float) -> None:
        self.rows.setdefault(node, []).append((t_s, meas, res))

    def arrays(self, node_ids: list[str], dt_s: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
        """(meas, twin) on a ``dt_s`` grid from the first residual (NaN where none)."""
        t0 = min((r[0][0] for r in self.rows.values() if r), default=0.0)
        t1 = max((r[-1][0] for r in self.rows.values() if r), default=0.0)
        n = int((t1 - t0) // dt_s) + 1
        meas = np.full((n, len(node_ids)), np.nan)
        twin = np.full((n, len(node_ids)), np.nan)
        for i, nid in enumerate(node_ids):
            for t, m, r in self.rows.get(nid, []):
                k = round((t - t0) / dt_s)
                if 0 <= k < n:
                    meas[k, i] = m
                    twin[k, i] = m - r
        return meas, twin


class VirtualBench:
    """Virtual rig + ground TC path in one process (see module docstring).

    Args:
        seed: rig seed (truth parameters, noise).
        ground: run the HIL ground segment (twin, anomaly...). Off = faster, TC path only.
        thermal_config: config path for the ground twin (default lab_rig.yaml; pass a merged
            calibrated file from :func:`zvezda.calib.write_merged`).
        anomaly_preset: detector preset of the ground (default the short warm-up, as live).
        thermal_inflation: if set, overrides ``whitener_sigma_inflation`` of every thermal residual
            channel (to study lab defaults; the live ground keeps its own).
        quiet: no random probe CRC failures (deterministic test runs).
        record_path: also write everything (node + ground) to an MCAP file.
        probe_bias_c: subtract these probe biases (from a calibration overlay) from the readings the
            ground twin sees -- a study of a bias-correcting ingest; the live ground does not do this.
        ground_delay_s: start the ground segment only after this much bench time (the rig runs
            nominal before: like restarting the ground segment on a settled rig).
    """

    def __init__(self, *, seed: int = 1, ground: bool = True, thermal_config: str | Path | None = None,
                 anomaly_preset: Mapping[str, Any] | None = SHORT_WARMUP_PRESET,
                 thermal_inflation: float | None = None, quiet: bool = True,
                 rig_cfg: Mapping[str, Any] | None = None, record_path: str | Path | None = None,
                 record_meta: Mapping[str, Any] | None = None, probe_bias_c: Mapping[str, float] | None = None,
                 ground_delay_s: float = 0.0) -> None:
        cfg = dict(rig_cfg or load_config())
        if quiet:
            cfg["probes"] = {**cfg["probes"], "crc_fail_prob": 0.0}
        self.rig = RigModel(cfg, seed=seed)
        self.mirror = SupervisorMirror(self._send)
        self.mirror.link_ok = True
        self.tc = GroundTcService(self.mirror, emulated=True)
        self.ground: HilGround | None = None
        self._ground_args = (thermal_config or LAB_YAML, anomaly_preset, thermal_inflation)
        self._ground_at_us = round(ground_delay_s * 1e6) if ground else None
        self.probe_bias_c = {str(k): float(v) for k, v in (probe_bias_c or {}).items()}
        if ground and ground_delay_s <= 0:
            self.start_ground()
        self.node_envelopes: list[Envelope] = []
        self.events: list[Envelope] = []
        self.reports: list[TcReport] = []
        self.track = TrackLog()
        self.last_hk_t_us: int | None = None
        self._hb = 0
        self._outbox: list[tuple[int, Any]] = []
        self.ground_t0_s = 0.0
        self.recorder = None
        if record_path is not None:
            from zvezda.record import Recorder, config_hash

            Path(record_path).parent.mkdir(parents=True, exist_ok=True)
            meta = {"config_hash": config_hash([thermal_config or LAB_YAML]), "seed": seed,
                    "source": "virtual-inprocess", "created_by": "zvezda.tvac.bench", **dict(record_meta or {})}
            self.recorder = Recorder(record_path, meta)

    def start_ground(self) -> None:
        """(Re)build the HIL ground segment now (twin initialises from the next readings)."""
        config, preset, inflation = self._ground_args
        self.ground = HilGround(config, anomaly_preset=preset)
        if inflation is not None:
            an = self.ground.anomaly
            for ch, c in list(an.residual_config.items()):
                if ch.startswith("thermal."):
                    an.residual_config[ch] = replace(c, whitener_sigma_inflation=float(inflation))
            an.reset()
            self.ground._tolerate_loss()
        self.ground_t0_s = self.t_s
        self._ground_at_us = None

    # ------------------------------------------------------------ time
    @property
    def t_us(self) -> int:
        """Ground timeline (ideal sync with the node's true time)."""
        return T_ORIGIN_US + self.rig.t_us

    @property
    def t_s(self) -> float:
        return self.rig.t_us / 1e6

    # ------------------------------------------------------------ links
    def _send(self, tc_id: int, payload: Any) -> bool:
        self._outbox.append((tc_id, payload))
        return True

    def _deliver(self) -> None:
        while self._outbox:
            tc_id, payload = self._outbox.pop(0)
            env = wire.ground_envelope(wire.TC_SOURCE, tc_id, self.t_us, payload)
            self._route(self.rig.handle_tc(env))

    def _route(self, out: Iterable[tuple[str, Envelope]]) -> None:
        for channel, env in out:
            if channel == "sync":
                continue
            self._ground(replace(env, t_aligned_us=self.t_us, t_host_rx_us=self.t_us))

    def _ground(self, env: Envelope) -> None:
        self.mirror.observe(env)
        p = env.payload
        if isinstance(p, TcReport):
            self.reports.append(p)
            if env.source_id != wire.TC_SOURCE:
                self.tc.on_node_report(p)
        if env.source_id == wire.NODE_SOURCE_FMT.format(node=self.rig.node):
            self.last_hk_t_us = env.t_aligned_us
        if env.type in KEEP_TYPES and env.kind.name == "HW":
            self.node_envelopes.append(env)
        outs = [env]
        if self.ground is not None:
            gin = env
            if self.probe_bias_c and isinstance(p, ThermalReading) and p.node in self.probe_bias_c \
                    and env.source_id == wire.PROBE_SOURCE_FMT.format(node=p.node):
                gin = replace(env, payload=ThermalReading(p.node, p.temp_c - self.probe_bias_c[p.node]))
                p = gin.payload
            g = self.ground.process(gin)
            outs += g
            for x in g:
                q = x.payload
                if isinstance(q, Residual) and q.channel.startswith("thermal.") and "@" not in q.channel \
                        and isinstance(p, ThermalReading):
                    self.track.add(q.channel[8:], self.t_s, float(p.temp_c), float(q.value))
                elif isinstance(q, Event):
                    self.events.append(x)
        if self.recorder is not None:
            for x in outs:
                self.recorder.write(x)

    # ------------------------------------------------------------ operator actions
    def submit(self, command: str, args: Mapping[str, Any]) -> list[str]:
        """Arm + execute one telecommand through the ground TC service; returns the report stages."""
        tc_id, envs = self.tc.submit(command, dict(args), self.t_us, "arm")
        for e in envs:
            self._ground(e)
        stages = [e.payload.stage for e in envs if isinstance(e.payload, TcReport)]
        if "ARMED" in stages:
            _, envs = self.tc.submit(command, {"tc_id": tc_id}, self.t_us, "execute")
            for e in envs:
                self._ground(e)
            stages += [e.payload.stage for e in envs if isinstance(e.payload, TcReport)]
        n_before = len(self.reports)
        self._deliver()
        stages += [r.stage for r in self.reports[n_before:] if r.tc_id == tc_id]
        return stages

    def set_arm(self, on: bool) -> None:
        """Flip the (emulated) physical ARM switch."""
        self._route(self.rig.set_arm(on))

    def step(self) -> None:
        """Advance 100 ms: heartbeat (1 Hz), node step, ground TC timeouts."""
        if self._ground_at_us is not None and self.rig.t_us >= self._ground_at_us:
            self.start_ground()
        if self.rig.t_us % 1_000_000 == 0:
            self._hb += 1
            self._route(self.rig.handle_tc(wire.hk(wire.HEARTBEAT_SOURCE, self._hb, self.t_us,
                                                   {wire.HEARTBEAT_KEY: 1})))
        self._route(self.rig.step())
        for e in self.tc.tick(self.t_us):
            self._ground(e)

    def run_for(self, seconds: float, each_step: Callable[[VirtualBench], None] | None = None) -> None:
        for _ in range(round(seconds * 1e6 / STEP_US)):
            if each_step is not None:
                each_step(self)
            self.step()

    def run_tcs(self, tcs: Iterable[TimedTc], duration_s: float, t0_s: float | None = None) -> list[tuple[float, list[str]]]:
        """Play timed telecommands (times relative to ``t0_s``, default now) for ``duration_s``."""
        start = self.t_s if t0_s is None else t0_s
        pending = sorted(tcs, key=lambda x: x.t_s)
        done: list[tuple[float, list[str]]] = []

        def hook(b: VirtualBench) -> None:
            while pending and pending[0].t_s + start <= b.t_s + 1e-9:
                tc = pending.pop(0)
                done.append((b.t_s, b.submit(tc.command, tc.args)))

        self.run_for(duration_s, hook)
        return done

    # ------------------------------------------------------------ status / results
    @property
    def mode(self) -> Mode:
        return self.mirror.mode

    @property
    def arm_switch(self) -> bool:
        return self.mirror.arm_switch

    def hk_age_s(self) -> float:
        return math.inf if self.last_hk_t_us is None else (self.t_us - self.last_hk_t_us) / 1e6

    def anomaly_events(self, after_s: float = 0.0) -> list[Event]:
        """Residual-detector alarms (CUSUM/EWMA) raised ``after_s`` or later after the ground started."""
        t_lim = T_ORIGIN_US + (self.ground_t0_s + after_s) * 1e6
        return [e.payload for e in self.events
                if e.payload.code in ANOMALY_CODES and e.t_aligned_us >= t_lim]

    def close(self) -> None:
        if self.ground is not None and self.recorder is not None:
            for e in self.ground.flush(self.t_us):
                self.recorder.write(e)
        if self.recorder is not None:
            self.recorder.close()
            self.recorder = None
