"""Realistic proximity-operations sensor simulators (Stage 5).

Matches the specific hobby-grade modules documented in ``docs/plan.md`` §6.5 and
``docs/plan-critique.md`` §2:

* :class:`UltrasonicArraySim` — 3x **JSN-SR04T / HC-SR04** (lab stand-in for
  short-range proximity ops; ultrasound requires air and does not work in
  vacuum). Wide 30 deg cone, 0.22 m ring-down dead zone, max 4.0 m, multipath
  ghosts off hard angled surfaces, staggered round-robin firing schedule to
  prevent cross-talk, and injectable stuck-at faults per channel.
* :class:`Lidar2DSim` — **RPLIDAR A1-class** (5-10 Hz, 360 deg scan, range
  noise, dropouts on dark/shiny surfaces, and 3 sector minimum ranges in mm for
  FPGA ``fusion_vote``).
* :class:`RadarLD2450Sim` — **HLK-LD2450** 24 GHz mmWave radar reporting up to
  **3 targets** with ``(x_m, y_m, speed_mps)`` (NOT a synthetic point cloud).
* :class:`ThermalCameraMLX90640Sim` — **MLX90640** 32x24 IR camera at 4-8 Hz,
  +-1.5 degC accuracy, with physical Stefan-Boltzmann emissivity error on bare
  shiny metal versus Kapton / emissivity-tape targets.

All simulators are strictly driven by message time (integer microseconds) and
an explicit seeded ``numpy.random.Generator`` for bit-identical replay.
"""
from __future__ import annotations

import math

import numpy as np

from zvezda.fusion.models import (
    LidarScan,
    RadarFrame,
    RadarTarget,
    SonarMount,
    SonarReading,
    ThermalIrFrame,
)
from zvezda.sim.scene import Scene, raycast_2d, raycast_all_2d

SPEED_OF_SOUND_MPS = 343.0


def _make_rng(seed: int | np.random.Generator | None) -> np.random.Generator:
    """Return a seeded NumPy Generator from an int seed or existing Generator."""
    if isinstance(seed, np.random.Generator):
        return seed
    return np.random.default_rng(0 if seed is None else int(seed))


def _wrap_angle_rad(angle_rad: float) -> float:
    """Wrap an angle into ``[-pi, +pi]``."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def default_sonar_mounts() -> tuple[SonarMount, ...]:
    """Default 3-channel JSN-SR04T ultrasonic mount array (left, front, right)."""
    return (
        SonarMount(channel=0, name="left", angle_rad=math.radians(35.0)),
        SonarMount(channel=1, name="front", angle_rad=0.0),
        SonarMount(channel=2, name="right", angle_rad=math.radians(-35.0)),
    )


class UltrasonicArraySim:
    """Simulator for 3 staggered JSN-SR04T / HC-SR04 ultrasonic sensors.

    Firing is strictly round-robin (one channel per ``slot_period_us`` slot) to
    avoid inter-sensor acoustic cross-talk. This suite is explicitly a lab
    proximity-operations stand-in because ultrasound requires air.
    """

    def __init__(
        self,
        scene: Scene,
        *,
        mounts: tuple[SonarMount, ...] | None = None,
        seed: int | np.random.Generator = 1,
        slot_period_us: int = 60_000,
        range_noise_m: float = 0.008,
        ghost_prob: float = 0.25,
        cone_rays: int = 11,
        c_sound_mps: float = SPEED_OF_SOUND_MPS,
    ) -> None:
        self.scene = scene
        self.mounts = mounts or default_sonar_mounts()
        self._rng = _make_rng(seed)
        if slot_period_us <= 0:
            raise ValueError(f"slot_period_us must be > 0, got {slot_period_us!r}")
        self.slot_period_us = int(slot_period_us)
        self.range_noise_m = float(range_noise_m)
        self.ghost_prob = float(ghost_prob)
        self.cone_rays = max(3, int(cone_rays))
        self.c_sound_mps = float(c_sound_mps)

        self._next_channel_idx = 0
        self._next_slot_us = self.slot_period_us
        self._stuck: dict[int, float] = {}
        self._last_range_m: dict[int, float] = {}

    def _range_to_echo_us(self, range_m: float) -> int:
        """Convert one-way range in metres to round-trip echo pulse width in us."""
        return max(0, round(2.0 * range_m / self.c_sound_mps * 1_000_000.0))

    def inject_stuck(self, channel: int, stuck_m: float | None = None) -> float:
        """Freeze ``channel`` at ``stuck_m`` (or its last valid range)."""
        mounts_by_ch = {m.channel: m for m in self.mounts}
        if channel not in mounts_by_ch:
            raise ValueError(f"unknown sonar channel {channel!r}; expected one of {sorted(mounts_by_ch)}")
        mount = mounts_by_ch[channel]
        if stuck_m is None:
            val = self._last_range_m.get(channel, 0.85)
        else:
            val = float(stuck_m)
            if not math.isfinite(val) or val < 0.0 or val > mount.max_range_m:
                raise ValueError(
                    f"stuck_m must be finite and within [0.0, {mount.max_range_m}], got {stuck_m!r}"
                )
        self._stuck[channel] = val
        return val

    def clear_fault(self, channel: int) -> None:
        """Remove any injected stuck-at fault on ``channel``."""
        self._stuck.pop(channel, None)

    def stuck_value(self, channel: int) -> float | None:
        """Return active stuck-at value for ``channel``, or None."""
        return self._stuck.get(channel)

    def _measure_mount(self, mount: SonarMount, t_us: int) -> SonarReading:
        """Simulate one ultrasonic ping on ``mount`` at message time ``t_us``."""
        if mount.channel in self._stuck:
            frozen = self._stuck[mount.channel]
            return SonarReading(
                t_aligned_us=t_us,
                channel=mount.channel,
                mount_angle_rad=mount.angle_rad,
                fov_rad=mount.fov_rad,
                range_m=frozen,
                raw_echo_us=self._range_to_echo_us(frozen),
                valid=True,
                in_dead_zone=False,
                is_ghost=False,
                ghost_range_m=None,
                stuck_fault=True,
                ringdown_m=mount.min_range_m,
            )

        t_s = t_us * 1e-6
        half_fov = mount.fov_rad * 0.5
        nearest = None
        for i in range(self.cone_rays):
            frac = i / (self.cone_rays - 1)
            ang = mount.angle_rad - half_fov + frac * mount.fov_rad
            hit = raycast_2d(self.scene, (0.0, 0.0), ang, max_range_m=mount.max_range_m, t_s=t_s)
            if hit is not None and (nearest is None or hit.distance_m < nearest.distance_m):
                nearest = hit

        if nearest is None:
            return SonarReading(
                t_aligned_us=t_us,
                channel=mount.channel,
                mount_angle_rad=mount.angle_rad,
                fov_rad=mount.fov_rad,
                range_m=None,
                raw_echo_us=0,
                valid=False,
                in_dead_zone=False,
                ringdown_m=mount.min_range_m,
            )

        # JSN-SR04T ring-down / transducer blind zone (~0.20-0.25 m).
        if nearest.distance_m < mount.min_range_m:
            return SonarReading(
                t_aligned_us=t_us,
                channel=mount.channel,
                mount_angle_rad=mount.angle_rad,
                fov_rad=mount.fov_rad,
                range_m=None,
                raw_echo_us=0,
                valid=False,
                in_dead_zone=True,
                ringdown_m=mount.min_range_m,
            )

        true_r = nearest.distance_m
        # Hard angled surfaces can bounce acoustically via multipath and arrive late.
        is_ghost = False
        ghost_r: float | None = None
        if (
            nearest.obstacle.acoustic_reflectivity >= 0.88
            and nearest.incidence_rad >= math.radians(15.0)
            and float(self._rng.random()) < self.ghost_prob
        ):
            factor = float(self._rng.uniform(1.35, 1.85))
            ghost_r = min(mount.max_range_m, true_r * factor)
            is_ghost = True
            measured = ghost_r + float(self._rng.normal(0.0, self.range_noise_m))
        else:
            measured = true_r + float(self._rng.normal(0.0, self.range_noise_m))

        measured = max(mount.min_range_m, min(mount.max_range_m, measured))
        echo_us = self._range_to_echo_us(measured)
        # Re-quantize reported range to 1 us echo timer resolution.
        quant_r = echo_us * 1e-6 * self.c_sound_mps * 0.5
        self._last_range_m[mount.channel] = quant_r

        return SonarReading(
            t_aligned_us=t_us,
            channel=mount.channel,
            mount_angle_rad=mount.angle_rad,
            fov_rad=mount.fov_rad,
            range_m=quant_r,
            raw_echo_us=echo_us,
            valid=True,
            in_dead_zone=False,
            is_ghost=is_ghost,
            ghost_range_m=ghost_r,
            stuck_fault=False,
            ringdown_m=mount.min_range_m,
        )

    def fire_next(self, t_us: int) -> SonarReading:
        """Fire exactly one ultrasonic channel in staggered round-robin order."""
        mount = self.mounts[self._next_channel_idx]
        self._next_channel_idx = (self._next_channel_idx + 1) % len(self.mounts)
        self._next_slot_us = max(self._next_slot_us + self.slot_period_us, t_us + self.slot_period_us)
        return self._measure_mount(mount, t_us)

    def step(self, t_us: int) -> list[SonarReading]:
        """Advance staggered firing schedule and return all pings due up to ``t_us``."""
        readings: list[SonarReading] = []
        while self._next_slot_us <= t_us:
            slot_t = self._next_slot_us
            mount = self.mounts[self._next_channel_idx]
            self._next_channel_idx = (self._next_channel_idx + 1) % len(self.mounts)
            self._next_slot_us += self.slot_period_us
            readings.append(self._measure_mount(mount, slot_t))
        return readings

    def reset(self) -> None:
        """Reset firing schedule and fault state (keeps scene)."""
        self._next_channel_idx = 0
        self._next_slot_us = self.slot_period_us
        self._stuck.clear()
        self._last_range_m.clear()


class Lidar2DSim:
    """RPLIDAR A1-class 2D scanning LiDAR (5-10 Hz, 360 deg).

    Models range noise, optical dropouts on dark/shiny low-reflectivity surfaces,
    and computes 3 sector minimum ranges ``(left, front, right)`` in millimetres
    to feed FPGA ``fusion_vote``.
    """

    def __init__(
        self,
        scene: Scene,
        *,
        seed: int | np.random.Generator = 2,
        scan_hz: float = 7.5,
        num_beams: int = 180,
        min_range_m: float = 0.15,
        max_range_m: float = 6.0,
        range_noise_m: float = 0.012,
        dropout_rate_base: float = 0.005,
    ) -> None:
        if not (5.0 <= scan_hz <= 10.0):
            raise ValueError(f"RPLIDAR A1 scan_hz must be within [5, 10] Hz, got {scan_hz}")
        self.scene = scene
        self._rng = _make_rng(seed)
        self.scan_hz = float(scan_hz)
        self.period_us = round(1_000_000.0 / self.scan_hz)
        if num_beams <= 0:
            raise ValueError(f"num_beams must be > 0, got {num_beams!r}")
        self.num_beams = int(num_beams)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.range_noise_m = float(range_noise_m)
        self.dropout_rate_base = float(dropout_rate_base)
        self._next_scan_us = 0

    def _dropout_probability(self, reflectivity: float, incidence_rad: float) -> float:
        """Estimate probability of a missed LiDAR return for a surface hit."""
        if reflectivity <= 0.15:
            p = 0.88
        elif reflectivity < 0.45:
            p = self.dropout_rate_base + 0.88 * (0.45 - reflectivity) / 0.30
        else:
            p = self.dropout_rate_base
        if reflectivity < 0.50 and incidence_rad > math.radians(60.0):
            p += 0.25
        return max(0.0, min(0.98, p))

    @staticmethod
    def compute_sector_mins_mm(
        angles_rad: tuple[float, ...],
        ranges_m: tuple[float | None, ...],
        max_range_m: float,
    ) -> tuple[int, int, int]:
        """Compute ``(left_mm, front_mm, right_mm)`` minimum valid ranges.

        Matches TC ``0x287 LIDAR_SECTORS`` in ``fpga/CONTRACTS.md``: returns
        ``0xFFFF`` when a sector has zero valid beams.

        Sectors align with the 3-channel ultrasonic array:
            * ``left``: ``[+25 deg, +90 deg]``
            * ``front``: ``(-25 deg, +25 deg)``
            * ``right``: ``[-90 deg, -25 deg]``
        """
        invalid_mm = 0xFFFF
        max_mm = min(invalid_mm - 1, round(max_range_m * 1000.0))
        left_min = invalid_mm
        front_min = invalid_mm
        right_min = invalid_mm
        edge_25 = math.radians(25.0)
        edge_90 = math.radians(90.0)
        for ang, rng in zip(angles_rad, ranges_m, strict=True):
            if rng is None or not math.isfinite(rng):
                continue
            r_mm = max(0, min(max_mm, round(rng * 1000.0)))
            a = _wrap_angle_rad(ang)
            if edge_25 <= a <= edge_90:
                left_min = min(left_min, r_mm)
            elif -edge_25 < a < edge_25:
                front_min = min(front_min, r_mm)
            elif -edge_90 <= a <= -edge_25:
                right_min = min(right_min, r_mm)
        return (left_min, front_min, right_min)

    @staticmethod
    def compute_sector_valid_mask(sector_mins_mm: tuple[int, int, int]) -> int:
        """Return TC ``0x287`` valid mask bits ``[2:0] = {right, front, left}``."""
        left_mm, front_mm, right_mm = sector_mins_mm
        return (
            (0x1 if left_mm != 0xFFFF else 0)
            | (0x2 if front_mm != 0xFFFF else 0)
            | (0x4 if right_mm != 0xFFFF else 0)
        )

    def scan(self, t_us: int) -> LidarScan:
        """Capture a full 360-degree scan at message time ``t_us``."""
        t_s = t_us * 1e-6
        angles: list[float] = []
        ranges: list[float | None] = []
        intensities: list[float] = []
        dropouts = 0

        for i in range(self.num_beams):
            ang = -math.pi + (2.0 * math.pi * i) / self.num_beams
            angles.append(ang)
            hit = raycast_2d(self.scene, (0.0, 0.0), ang, max_range_m=self.max_range_m, t_s=t_s)
            if hit is None:
                ranges.append(None)
                intensities.append(0.0)
                continue
            p_drop = self._dropout_probability(hit.obstacle.lidar_reflectivity, hit.incidence_rad)
            if float(self._rng.random()) < p_drop:
                ranges.append(None)
                intensities.append(0.0)
                dropouts += 1
                continue
            r_meas = hit.distance_m + float(self._rng.normal(0.0, self.range_noise_m))
            if r_meas < self.min_range_m or r_meas > self.max_range_m:
                ranges.append(None)
                intensities.append(0.0)
                dropouts += 1
                continue
            ranges.append(r_meas)
            intensities.append(max(0.0, min(1.0, hit.obstacle.lidar_reflectivity * math.cos(hit.incidence_rad))))

        angles_t = tuple(angles)
        ranges_t = tuple(ranges)
        sector_mins = self.compute_sector_mins_mm(angles_t, ranges_t, self.max_range_m)
        sector_valid_mask = self.compute_sector_valid_mask(sector_mins)
        return LidarScan(
            t_aligned_us=t_us,
            angles_rad=angles_t,
            ranges_m=ranges_t,
            intensities=tuple(intensities),
            dropout_count=dropouts,
            sector_mins_mm=sector_mins,
            max_range_m=self.max_range_m,
            sector_valid_mask=sector_valid_mask,
        )

    def maybe_scan(self, t_us: int) -> LidarScan | None:
        """Emit a scan when the sensor period has elapsed, otherwise None."""
        if t_us < self._next_scan_us:
            return None
        self._next_scan_us = t_us + self.period_us
        return self.scan(t_us)

    def reset(self) -> None:
        """Reset scan scheduler."""
        self._next_scan_us = 0


class RadarLD2450Sim:
    """HLK-LD2450 24 GHz mmWave radar simulator (max 3 tracked targets).

    Outputs ``(x_m, y_m, speed_mps)`` for up to 3 targets inside the +-60 deg
    forward FOV, matching the real HLK-LD2450 module instead of faking a point
    cloud. Moving targets are prioritized by Doppler sensitivity, followed by
    the nearest static reflectors (including dark optical absorbers).
    """

    MAX_TARGETS = 3

    def __init__(
        self,
        scene: Scene,
        *,
        seed: int | np.random.Generator = 3,
        update_hz: float = 10.0,
        fov_deg: float = 120.0,
        min_range_m: float = 0.20,
        max_range_m: float = 6.0,
        pos_noise_m: float = 0.03,
        speed_noise_mps: float = 0.04,
    ) -> None:
        self.scene = scene
        self._rng = _make_rng(seed)
        if not math.isfinite(update_hz) or update_hz <= 0.0:
            raise ValueError(f"update_hz must be finite and > 0, got {update_hz!r}")
        self.update_hz = float(update_hz)
        self.period_us = round(1_000_000.0 / self.update_hz)
        self.fov_rad = math.radians(fov_deg)
        self.min_range_m = float(min_range_m)
        self.max_range_m = float(max_range_m)
        self.pos_noise_m = float(pos_noise_m)
        self.speed_noise_mps = float(speed_noise_mps)
        self._next_frame_us = 0

    def frame(self, t_us: int) -> RadarFrame:
        """Capture one HLK-LD2450 target frame (0..3 targets) at ``t_us``."""
        t_s = t_us * 1e-6
        half_fov = self.fov_rad * 0.5
        candidates: list[tuple[bool, float, float, float, float, float]] = []
        for obs in self.scene.obstacles:
            cx, cy, _ = obs.center_at(t_s)
            rng = math.hypot(cx, cy)
            if rng < self.min_range_m or rng > self.max_range_m:
                continue
            az = math.atan2(cy, cx)
            if abs(az) > half_fov:
                continue
            vx, vy, _ = obs.velocity_at(t_s)
            ux, uy = cx / rng, cy / rng
            radial_speed = vx * ux + vy * uy
            snr_db = max(6.0, 28.0 - 10.0 * math.log10(max(rng, 0.25)) + (4.0 if obs.is_moving else 0.0))
            candidates.append((obs.is_moving, rng, cx, cy, radial_speed, snr_db))

        # LD2450 strongly favours moving targets, then nearest stationary objects.
        candidates.sort(key=lambda c: (not c[0], c[1]))
        targets: list[RadarTarget] = []
        for tid, (_, _, cx, cy, vr, snr_db) in enumerate(candidates[: self.MAX_TARGETS]):
            nx = cx + float(self._rng.normal(0.0, self.pos_noise_m))
            ny = cy + float(self._rng.normal(0.0, self.pos_noise_m))
            nv = vr + float(self._rng.normal(0.0, self.speed_noise_mps))
            targets.append(RadarTarget(target_id=tid, x_m=nx, y_m=ny, speed_mps=nv, snr_db=snr_db))

        return RadarFrame(
            t_aligned_us=t_us,
            targets=tuple(targets),
            max_range_m=self.max_range_m,
            fov_rad=self.fov_rad,
        )

    def maybe_frame(self, t_us: int) -> RadarFrame | None:
        """Emit a radar frame when the update period has elapsed."""
        if t_us < self._next_frame_us:
            return None
        self._next_frame_us = t_us + self.period_us
        return self.frame(t_us)

    def reset(self) -> None:
        """Reset frame scheduler."""
        self._next_frame_us = 0


class ThermalCameraMLX90640Sim:
    """MLX90640 32x24 IR thermal array simulator (4-8 Hz, +-1.5 degC accuracy).

    Models Stefan-Boltzmann apparent-temperature errors on low-emissivity bare
    metal versus high-emissivity Kapton / emissivity-tape targets:

        T_app^4 = (eps * T_obj^4 + (eps_assumed - eps) * T_amb^4) / eps_assumed
    """

    WIDTH = 32
    HEIGHT = 24

    def __init__(
        self,
        scene: Scene,
        *,
        seed: int | np.random.Generator = 4,
        refresh_hz: float = 4.0,
        hfov_deg: float = 55.0,
        vfov_deg: float = 35.0,
        assumed_emissivity: float = 0.95,
        accuracy_c: float = 1.5,
        max_range_m: float = 4.0,
    ) -> None:
        if not (4.0 <= refresh_hz <= 8.0):
            raise ValueError(f"MLX90640 refresh_hz must be within [4, 8] Hz, got {refresh_hz}")
        self.scene = scene
        self._rng = _make_rng(seed)
        self.refresh_hz = float(refresh_hz)
        self.period_us = round(1_000_000.0 / self.refresh_hz)
        self.hfov_rad = math.radians(hfov_deg)
        self.vfov_rad = math.radians(vfov_deg)
        self.assumed_emissivity = float(assumed_emissivity)
        self.accuracy_c = float(accuracy_c)
        self.max_range_m = float(max_range_m)
        # Fixed small per-sensor calibration bias within accuracy spec.
        self._cal_bias_c = float(self._rng.uniform(-0.4, 0.4))
        self._noise_std_c = self.accuracy_c / 3.0
        self._next_frame_us = 0

    @staticmethod
    def apparent_temp_c(
        true_temp_c: float,
        emissivity: float,
        ambient_temp_c: float,
        assumed_emissivity: float = 0.95,
    ) -> float:
        """Compute apparent IR temperature (degC) under emissivity mismatch."""
        eps = max(0.01, min(1.0, emissivity))
        eps_a = max(0.05, min(1.0, assumed_emissivity))
        t_obj_k4 = max(0.0, true_temp_c + 273.15) ** 4
        t_amb_k4 = max(0.0, ambient_temp_c + 273.15) ** 4
        rad = (eps * t_obj_k4 + (eps_a - eps) * t_amb_k4) / eps_a
        rad = max(1.0, rad)
        return rad**0.25 - 273.15

    def capture(self, t_us: int) -> ThermalIrFrame:
        """Capture one 32x24 thermal IR frame at message time ``t_us``."""
        t_s = t_us * 1e-6
        t_amb = self.scene.ambient_temp_c

        # Precompute horizontal column hits once (24x faster than per-pixel 2D raycasts).
        col_hits = []
        for col in range(self.WIDTH):
            # Left (+y) is col 0, right (-y) is col WIDTH-1.
            frac_x = (col + 0.5) / self.WIDTH
            az = (0.5 - frac_x) * self.hfov_rad
            col_hits.append(raycast_all_2d(self.scene, (0.0, 0.0), az, max_range_m=self.max_range_m, t_s=t_s))

        meas_rows: list[tuple[float, ...]] = []
        true_rows: list[tuple[float, ...]] = []
        eps_rows: list[tuple[float, ...]] = []
        noise = self._rng.normal(0.0, self._noise_std_c, size=(self.HEIGHT, self.WIDTH))

        for row in range(self.HEIGHT):
            # Top (+z) is row 0, bottom (-z) is row HEIGHT-1.
            frac_y = (row + 0.5) / self.HEIGHT
            el = (0.5 - frac_y) * self.vfov_rad
            tan_el = math.tan(el)
            m_row: list[float] = []
            t_row: list[float] = []
            e_row: list[float] = []
            for col in range(self.WIDTH):
                t_true = t_amb
                eps = self.assumed_emissivity
                for hit in col_hits[col]:
                    z_at_hit = hit.distance_m * tan_el
                    _, _, cz = hit.obstacle.center_at(t_s)
                    half_h = hit.obstacle.size[2] * 0.5
                    if (cz - half_h) <= z_at_hit <= (cz + half_h):
                        t_true = hit.obstacle.temp_c
                        eps = hit.obstacle.emissivity
                        break
                t_app = self.apparent_temp_c(t_true, eps, t_amb, self.assumed_emissivity)
                t_meas = t_app + self._cal_bias_c + float(noise[row, col])
                m_row.append(t_meas)
                t_row.append(t_true)
                e_row.append(eps)
            meas_rows.append(tuple(m_row))
            true_rows.append(tuple(t_row))
            eps_rows.append(tuple(e_row))

        return ThermalIrFrame(
            t_aligned_us=t_us,
            temps_c=tuple(meas_rows),
            width=self.WIDTH,
            height=self.HEIGHT,
            true_temps_c=tuple(true_rows),
            emissivity_map=tuple(eps_rows),
            assumed_emissivity=self.assumed_emissivity,
            accuracy_c=self.accuracy_c,
            refresh_hz=self.refresh_hz,
        )

    def maybe_capture(self, t_us: int) -> ThermalIrFrame | None:
        """Emit a thermal IR frame when the refresh period has elapsed."""
        if t_us < self._next_frame_us:
            return None
        self._next_frame_us = t_us + self.period_us
        return self.capture(t_us)

    def reset(self) -> None:
        """Reset frame scheduler."""
        self._next_frame_us = 0
