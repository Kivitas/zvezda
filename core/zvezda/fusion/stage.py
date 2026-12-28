"""Stage 5 perception fusion stage with L0 plausibility, L1 isolation, and recovery.

Coordinates:
    * :class:`~zvezda.sim.sensors.UltrasonicArraySim` (3x JSN-SR04T staggered)
    * :class:`~zvezda.sim.sensors.Lidar2DSim` (RPLIDAR A1-class + sector mins)
    * :class:`~zvezda.sim.sensors.RadarLD2450Sim` (HLK-LD2450, <= 3 targets)
    * :class:`~zvezda.sim.sensors.ThermalCameraMLX90640Sim` (32x24 @ 4-8 Hz)
    * :class:`~zvezda.fusion.grid.OccupancyGrid2D` (Bayesian log-odds grid)
    * :class:`~zvezda.fdir.modes.ModeMachine` (NOMINAL <-> DEGRADED transitions)

Stage 5 Exit Criterion:
    When a sonar channel sticks:
      1. L0 emits ``PLAUS_STUCK`` (``level="L0"``, ``subsystem="sonar"``).
      2. L1 isolates the channel (``FDIR_ISOLATE``, ``level="L1"``).
      3. Mode transitions ``NOMINAL -> DEGRADED`` (mission continues).
      4. Isolated channel is excluded from :class:`OccupancyGrid2D` fusion so
         cross-sensor disagreement drops back down.
      5. After ``re_enable_n`` consecutive valid, changing, in-range samples,
         L1 emits ``FDIR_RECOVER``, re-enables the channel, and transitions
         ``DEGRADED -> NOMINAL`` once all channels are healthy.
"""
from __future__ import annotations

from collections import deque
from typing import Any

import numpy as np

from zvezda.anomaly.plausibility import RangeCheck, RateCheck
from zvezda.fdir.modes import Emitter, ModeMachine
from zvezda.fusion.grid import OccupancyGrid2D
from zvezda.fusion.models import (
    FusionSnapshot,
    LidarScan,
    RadarFrame,
    SonarReading,
    ThermalIrFrame,
)
from zvezda.messages import Envelope, Event, Mode, Severity, SourceKind
from zvezda.sim.scene import Scene, default_prox_ops_scene
from zvezda.sim.sensors import (
    Lidar2DSim,
    RadarLD2450Sim,
    ThermalCameraMLX90640Sim,
    UltrasonicArraySim,
)


class FusionStage:
    """Deterministic message-time perception fusion and sonar FDIR stage."""

    def __init__(
        self,
        scene: Scene | None = None,
        *,
        seed: int = 42,
        stuck_n: int = 5,
        stuck_eps_m: float = 1e-4,
        re_enable_n: int = 5,
        max_rate_mps: float = 12.0,
        grid_size: int = 48,
        grid_extent_m: float = 2.0,
        ghost_prob: float = 0.25,
        source_kind: SourceKind = SourceKind.SIM,
    ) -> None:
        self.scene = scene or default_prox_ops_scene()
        self.seed = int(seed)
        self.stuck_n = max(2, int(stuck_n))
        self.stuck_eps_m = float(stuck_eps_m)
        self.re_enable_n = max(1, int(re_enable_n))
        self.max_rate_mps = float(max_rate_mps)
        self.grid_size = int(grid_size)
        self.grid_extent_m = float(grid_extent_m)
        self.ghost_prob = float(ghost_prob)
        self.source_kind = source_kind

        self._init_state()

    def _init_state(self) -> None:
        """Initialize or reset sensors, grid, FDIR state, and mode machine."""
        ss = np.random.SeedSequence(self.seed)
        s_sonar, s_lidar, s_radar, s_ir = ss.spawn(4)

        self.sonar = UltrasonicArraySim(
            self.scene,
            seed=np.random.default_rng(s_sonar),
            ghost_prob=self.ghost_prob,
        )
        self.lidar = Lidar2DSim(self.scene, seed=np.random.default_rng(s_lidar))
        self.radar = RadarLD2450Sim(self.scene, seed=np.random.default_rng(s_radar))
        self.thermal_ir = ThermalCameraMLX90640Sim(self.scene, seed=np.random.default_rng(s_ir))

        channels = tuple(m.channel for m in self.sonar.mounts)
        self._mounts = {m.channel: m for m in self.sonar.mounts}
        self.grid = OccupancyGrid2D(
            size=self.grid_size,
            extent_m=self.grid_extent_m,
            sonar_min_range_m=self.sonar.mounts[0].min_range_m,
            sonar_channels=channels,
        )

        self._emitter = Emitter("fpga.sonar_fdir", self.source_kind)
        self._mode_emitter = Emitter("onboard.supervisor", self.source_kind)
        self._mode_machine = ModeMachine(emitter=self._mode_emitter)
        init_mode = self._mode_machine.transition(Mode.NOMINAL, "self_test_ok", 0)

        self.t_us = 0
        self._isolated: set[int] = set()
        self._range_checks = {
            ch: RangeCheck(self._mounts[ch].min_range_m, self._mounts[ch].max_range_m) for ch in channels
        }
        self._rate_checks = {ch: RateCheck(self.max_rate_mps) for ch in channels}
        self._prev_range: dict[int, float | None] = {ch: None for ch in channels}
        self._prev_t_us: dict[int, int | None] = {ch: None for ch in channels}
        self._stuck_count: dict[int, int] = {ch: 0 for ch in channels}
        self._stuck_first_t_us: dict[int, int] = {ch: 0 for ch in channels}
        self._stuck_armed: dict[int, bool] = {ch: True for ch in channels}
        self._recovery_good: dict[int, int] = {ch: 0 for ch in channels}

        self._last_sonar: dict[int, SonarReading] = {}
        self._last_lidar: LidarScan | None = None
        self._last_radar: RadarFrame | None = None
        self._last_thermal: ThermalIrFrame | None = None

        self._events: deque[Envelope] = deque(maxlen=120)
        self._mode_history: deque[Envelope] = deque(maxlen=40)
        self._mode_history.append(init_mode)
        self.last_step_events: list[Envelope] = []

    def reset(self) -> None:
        """Reset the entire stage back to ``t_us = 0`` deterministically."""
        self._init_state()

    @property
    def mode(self) -> Mode:
        """Current FDIR operating mode."""
        return self._mode_machine.mode

    @property
    def isolated_channels(self) -> list[str]:
        """Sorted list of currently isolated channel identifiers (e.g. ``'sonar.1'``)."""
        return [f"sonar.{ch}" for ch in sorted(self._isolated)]

    @property
    def events(self) -> list[Envelope]:
        """Recent emitted event and mode-change envelopes."""
        return list(self._events)

    def _emit_event(
        self,
        t_us: int,
        code: str,
        severity: Severity,
        channel: str,
        message: str,
        *,
        level: str = "",
        subsystem: str = "sonar",
        data: dict[str, Any] | None = None,
    ) -> Envelope:
        env = self._emitter(
            t_us,
            Event(
                code=code,
                severity=severity,
                subsystem=subsystem,
                channel=channel,
                message=message,
                level=level,
                data=data or {},
            ),
        )
        self._events.append(env)
        return env

    def inject_sonar_fault(self, channel: int, stuck_m: float | None = None) -> list[Envelope]:
        """Inject a stuck-at fault on ultrasonic ``channel`` (0, 1, or 2)."""
        frozen = self.sonar.inject_stuck(channel, stuck_m)
        env = self._emit_event(
            self.t_us,
            "FAULT_INJECTED",
            Severity.INFO,
            f"sonar.{channel}",
            f"Injected stuck-at fault on sonar.{channel} at {frozen:.3f} m",
            level="",
            data={"fault": "sonar_stuck", "channel": channel, "stuck_m": round(frozen, 4)},
        )
        return [env]

    def clear_sonar_fault(self, channel: int) -> list[Envelope]:
        """Clear an injected stuck-at fault on ultrasonic ``channel``.

        If the channel is currently isolated, it stays excluded until
        ``re_enable_n`` consecutive valid, changing, in-range samples arrive.
        """
        if channel not in self._mounts:
            raise ValueError(f"unknown sonar channel {channel!r}")
        self.sonar.clear_fault(channel)
        env = self._emit_event(
            self.t_us,
            "FAULT_CLEARED",
            Severity.INFO,
            f"sonar.{channel}",
            f"Cleared stuck-at fault on sonar.{channel}; awaiting {self.re_enable_n} good samples",
            level="",
            data={"fault": "sonar_stuck", "channel": channel, "re_enable_n": self.re_enable_n},
        )
        return [env]

    def _check_sonar_l0_and_fdir(self, reading: SonarReading) -> list[Envelope]:
        """Run L0 plausibility checks, L1 isolation, and recovery on one sonar reading."""
        emitted: list[Envelope] = []
        ch = reading.channel
        ch_name = f"sonar.{ch}"
        mount = self._mounts[ch]
        t_us = reading.t_aligned_us

        if not reading.valid or reading.range_m is None or reading.in_dead_zone:
            self._stuck_count[ch] = 0
            self._prev_range[ch] = None
            self._prev_t_us[ch] = None
            self._stuck_armed[ch] = True
            if ch in self._isolated:
                self._recovery_good[ch] = 0
            return emitted

        r = reading.range_m
        range_alarms = self._range_checks[ch].check(t_us, r)
        for alarm in range_alarms:
            emitted.append(
                self._emit_event(
                    t_us,
                    alarm.code,
                    Severity.MEDIUM,
                    ch_name,
                    f"{ch_name} range {r:.3f} m outside [{mount.min_range_m:.2f}, {mount.max_range_m:.2f}] m",
                    level="L0",
                    data={
                        "stat": round(alarm.stat, 4),
                        "threshold": round(alarm.threshold, 4),
                        "direction": alarm.direction,
                        "first_t_us": alarm.first_t_us,
                    },
                )
            )

        rate_alarms = self._rate_checks[ch].check(t_us, r)
        for alarm in rate_alarms:
            emitted.append(
                self._emit_event(
                    t_us,
                    alarm.code,
                    Severity.MEDIUM,
                    ch_name,
                    f"{ch_name} rate {alarm.stat:.2f} m/s exceeded {alarm.threshold:.2f} m/s",
                    level="L0",
                    data={
                        "stat": round(alarm.stat, 4),
                        "threshold": round(alarm.threshold, 4),
                        "direction": alarm.direction,
                        "first_t_us": alarm.first_t_us,
                    },
                )
            )

        prev_r = self._prev_range[ch]
        changed = prev_r is not None and abs(r - prev_r) > self.stuck_eps_m
        if prev_r is not None and not changed:
            self._stuck_count[ch] += 1
        else:
            self._stuck_count[ch] = 1
            self._stuck_first_t_us[ch] = t_us
            self._stuck_armed[ch] = True

        # L0 stuck-at detection -> L1 isolation -> NOMINAL -> DEGRADED.
        if self._stuck_count[ch] >= self.stuck_n and self._stuck_armed[ch]:
            self._stuck_armed[ch] = False
            delta = 0.0 if prev_r is None else abs(r - prev_r)
            emitted.append(
                self._emit_event(
                    t_us,
                    "PLAUS_STUCK",
                    Severity.MEDIUM,
                    ch_name,
                    f"{ch_name} stuck at {r:.3f} m for {self._stuck_count[ch]} consecutive samples",
                    level="L0",
                    data={
                        "stat": round(delta, 6),
                        "threshold": self.stuck_eps_m,
                        "direction": "-",
                        "first_t_us": self._stuck_first_t_us[ch],
                        "consecutive": self._stuck_count[ch],
                        "value_m": round(r, 4),
                    },
                )
            )
            if ch not in self._isolated:
                self._isolated.add(ch)
                self._recovery_good[ch] = 0
                self.grid.set_sonar_isolated(ch, True)
                emitted.append(
                    self._emit_event(
                        t_us,
                        "FDIR_ISOLATE",
                        Severity.HIGH,
                        ch_name,
                        f"Isolated {ch_name} from occupancy grid fusion due to PLAUS_STUCK",
                        level="L1",
                        data={"reason": "PLAUS_STUCK", "channel": ch, "stuck_m": round(r, 4)},
                    )
                )
                if self._mode_machine.mode is Mode.NOMINAL:
                    mc_env = self._mode_machine.transition(
                        Mode.DEGRADED, f"{ch_name} isolated: PLAUS_STUCK", t_us
                    )
                    self._mode_history.append(mc_env)
                    emitted.append(mc_env)

        # L1 recovery after N consecutive valid, changing, in-range samples.
        elif ch in self._isolated:
            in_bounds = mount.min_range_m <= r <= mount.max_range_m
            prev_t = self._prev_t_us[ch]
            rate_ok = prev_t is None or (
                t_us > prev_t
                and abs(r - (prev_r if prev_r is not None else r)) / ((t_us - prev_t) * 1e-6)
                <= self.max_rate_mps
            )
            if in_bounds and not range_alarms and not rate_alarms and rate_ok and changed:
                self._recovery_good[ch] += 1
            else:
                self._recovery_good[ch] = 0

            if self._recovery_good[ch] >= self.re_enable_n:
                self._isolated.discard(ch)
                self._recovery_good[ch] = 0
                self._stuck_count[ch] = 1
                self._stuck_armed[ch] = True
                self.grid.set_sonar_isolated(ch, False)
                emitted.append(
                    self._emit_event(
                        t_us,
                        "FDIR_RECOVER",
                        Severity.INFO,
                        ch_name,
                        f"Re-enabled {ch_name} after {self.re_enable_n} valid changing samples",
                        level="L1",
                        data={"channel": ch, "good_samples": self.re_enable_n},
                    )
                )
                if not self._isolated and self._mode_machine.mode is Mode.DEGRADED:
                    # L1 autonomous recovery per docs/plan.md §4.3 FMECA ("Re-enable after N good samples").
                    mc_env = self._mode_machine.recover_degraded(
                        f"{ch_name} recovered after {self.re_enable_n} good samples",
                        t_us,
                    )
                    self._mode_history.append(mc_env)
                    emitted.append(mc_env)

        prev_t = self._prev_t_us[ch]
        if prev_t is None or t_us > prev_t:
            self._prev_range[ch] = r
            self._prev_t_us[ch] = t_us
        return emitted

    def step(self, dt_s: float = 0.18) -> FusionSnapshot:
        """Advance simulation and fusion deterministically by ``dt_s`` seconds.

        Default ``dt_s = 0.18`` matches one complete staggered 3-channel
        JSN-SR04T round-robin cycle (3 x 60 ms).
        """
        dt_us = max(0, round(dt_s * 1_000_000.0))
        self.t_us += dt_us
        emitted: list[Envelope] = []

        for reading in self.sonar.step(self.t_us):
            self._last_sonar[reading.channel] = reading
            emitted.extend(self._check_sonar_l0_and_fdir(reading))
            if reading.channel not in self._isolated:
                self.grid.update_sonar(reading)

        scan = self.lidar.maybe_scan(self.t_us)
        if scan is not None:
            self._last_lidar = scan
            self.grid.update_lidar(scan)

        radar_frame = self.radar.maybe_frame(self.t_us)
        if radar_frame is not None:
            self._last_radar = radar_frame
            self.grid.update_radar(radar_frame)

        ir_frame = self.thermal_ir.maybe_capture(self.t_us)
        if ir_frame is not None:
            self._last_thermal = ir_frame

        self.last_step_events = emitted
        return self.snapshot()

    def snapshot(self) -> FusionSnapshot:
        """Build a JSON-serializable :class:`FusionSnapshot` of current state."""
        t_s = self.t_us * 1e-6
        grid_dict = self.grid.to_dict()

        sonar_list: list[dict[str, Any]] = []
        for mount in self.sonar.mounts:
            ch = mount.channel
            last = self._last_sonar.get(ch)
            entry: dict[str, Any] = (
                last.to_dict()
                if last is not None
                else {
                    "t_aligned_us": self.t_us,
                    "channel": ch,
                    "mount_angle_rad": round(mount.angle_rad, 6),
                    "mount_angle_deg": round(mount.angle_rad * 57.2957795, 2),
                    "fov_rad": round(mount.fov_rad, 6),
                    "fov_deg": round(mount.fov_rad * 57.2957795, 2),
                    "range_m": None,
                    "raw_echo_us": 0,
                    "valid": False,
                    "in_dead_zone": False,
                    "is_ghost": False,
                    "ghost_range_m": None,
                    "stuck_fault": False,
                    "ringdown_m": mount.min_range_m,
                    "module": "JSN-SR04T",
                }
            )
            entry["name"] = mount.name
            entry["isolated"] = ch in self._isolated
            entry["stuck_count"] = self._stuck_count[ch]
            entry["recovery_good_count"] = self._recovery_good[ch]
            entry["fault_injected"] = self.sonar.stuck_value(ch) is not None
            sonar_list.append(entry)

        lidar_dict = (
            self._last_lidar.to_dict()
            if self._last_lidar is not None
            else {
                "t_aligned_us": self.t_us,
                "module": "RPLIDAR-A1",
                "beam_count": 0,
                "dropout_count": 0,
                "dropout_angles_rad": [],
                "max_range_m": self.lidar.max_range_m,
                "sector_mins_mm": {"left": 0xFFFF, "front": 0xFFFF, "right": 0xFFFF},
                "sector_valid_mask": 0,
                "points": [],
            }
        )
        radar_dict = (
            self._last_radar.to_dict()
            if self._last_radar is not None
            else {
                "t_aligned_us": self.t_us,
                "module": "HLK-LD2450",
                "max_targets": 3,
                "max_range_m": self.radar.max_range_m,
                "fov_deg": 120.0,
                "targets": [],
            }
        )
        ir_dict = (
            self._last_thermal.to_dict()
            if self._last_thermal is not None
            else {
                "t_aligned_us": self.t_us,
                "module": "MLX90640",
                "width": self.thermal_ir.WIDTH,
                "height": self.thermal_ir.HEIGHT,
                "refresh_hz": self.thermal_ir.refresh_hz,
                "accuracy_c": self.thermal_ir.accuracy_c,
                "assumed_emissivity": self.thermal_ir.assumed_emissivity,
                "min_c": self.scene.ambient_temp_c,
                "max_c": self.scene.ambient_temp_c,
                "temps_c": [],
            }
        )

        metrics = {
            **grid_dict["stats"],
            "stuck_n": self.stuck_n,
            "re_enable_n": self.re_enable_n,
            "isolated_count": len(self._isolated),
            "lidar_dropouts": lidar_dict["dropout_count"],
            "radar_target_count": len(radar_dict["targets"]),
            "sonar_slot_period_ms": round(self.sonar.slot_period_us / 1000.0, 1),
        }

        return FusionSnapshot(
            t_aligned_us=self.t_us,
            mode=self._mode_machine.mode.value,
            isolated_channels=self.isolated_channels,
            grid=grid_dict,
            sonar=sonar_list,
            sonar_mounts=[m.to_dict() for m in self.sonar.mounts],
            lidar=lidar_dict,
            radar=radar_dict,
            thermal_ir=ir_dict,
            scene_obstacles=self.scene.obstacle_states(t_s),
            events=[e.to_dict() for e in self._events],
            mode_history=[m.to_dict() for m in self._mode_history],
            metrics=metrics,
        )
