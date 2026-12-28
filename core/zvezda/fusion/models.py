"""Data models for perception sensors and 2D occupancy-grid fusion (Stage 5).

These dataclasses are the in-process representation for Stage 5 perception
sensors (JSN-SR04T/HC-SR04 ultrasonic array, RPLIDAR A1-class 2D LiDAR,
HLK-LD2450 3-target mmWave radar, and MLX90640 32x24 thermal camera) and the
JSON-serializable :class:`FusionSnapshot` returned by ``GET /api/fusion``.

All timestamps are integer microseconds on the aligned message timeline.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class SonarMount:
    """Mounting geometry and physical range limits of one ultrasonic sensor."""

    channel: int
    name: str
    angle_rad: float
    fov_rad: float = math.radians(30.0)
    min_range_m: float = 0.22
    max_range_m: float = 4.0

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable representation."""
        return {
            "channel": self.channel,
            "name": self.name,
            "angle_rad": round(self.angle_rad, 6),
            "angle_deg": round(math.degrees(self.angle_rad), 2),
            "fov_rad": round(self.fov_rad, 6),
            "fov_deg": round(math.degrees(self.fov_rad), 2),
            "min_range_m": self.min_range_m,
            "max_range_m": self.max_range_m,
        }


@dataclass(frozen=True)
class SonarReading:
    """Single measurement from one JSN-SR04T / HC-SR04 ultrasonic channel.

    Ultrasonic sonar requires air and is explicitly framed as a proximity-ops
    lab stand-in for short-range sensing (see docs/plan.md section 1 & 6.5).
    """

    t_aligned_us: int
    channel: int
    mount_angle_rad: float
    fov_rad: float
    range_m: float | None
    raw_echo_us: int
    valid: bool
    in_dead_zone: bool = False
    is_ghost: bool = False
    ghost_range_m: float | None = None
    stuck_fault: bool = False
    ringdown_m: float = 0.22
    module: str = "JSN-SR04T"

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable representation."""
        return {
            "t_aligned_us": self.t_aligned_us,
            "channel": self.channel,
            "mount_angle_rad": round(self.mount_angle_rad, 6),
            "mount_angle_deg": round(math.degrees(self.mount_angle_rad), 2),
            "fov_rad": round(self.fov_rad, 6),
            "fov_deg": round(math.degrees(self.fov_rad), 2),
            "range_m": round(self.range_m, 4) if self.range_m is not None else None,
            "raw_echo_us": self.raw_echo_us,
            "valid": self.valid,
            "in_dead_zone": self.in_dead_zone,
            "is_ghost": self.is_ghost,
            "ghost_range_m": round(self.ghost_range_m, 4) if self.ghost_range_m is not None else None,
            "stuck_fault": self.stuck_fault,
            "ringdown_m": self.ringdown_m,
            "module": self.module,
        }


@dataclass(frozen=True)
class LidarScan:
    """One 360-degree scan from an RPLIDAR A1-class 2D LiDAR.

    ``sector_mins_mm`` provides ``(left_mm, front_mm, right_mm)`` minimum ranges
    in millimetres (``0xFFFF`` when empty) and ``sector_valid_mask`` packs bits
    ``[2:0] = {right, front, left}`` to feed FPGA TC ``0x287 LIDAR_SECTORS``.
    """

    t_aligned_us: int
    angles_rad: tuple[float, ...]
    ranges_m: tuple[float | None, ...]
    intensities: tuple[float, ...]
    dropout_count: int
    sector_mins_mm: tuple[int, int, int]
    max_range_m: float = 6.0
    module: str = "RPLIDAR-A1"
    sector_valid_mask: int = -1

    def __post_init__(self) -> None:
        if self.sector_valid_mask < 0:
            left_mm, front_mm, right_mm = self.sector_mins_mm
            mask = (
                (0x1 if left_mm != 0xFFFF else 0)
                | (0x2 if front_mm != 0xFFFF else 0)
                | (0x4 if right_mm != 0xFFFF else 0)
            )
            object.__setattr__(self, "sector_valid_mask", mask)
        elif self.sector_valid_mask > 0x7:
            raise ValueError(
                f"sector_valid_mask must fit in 3 bits [0..7], got {self.sector_valid_mask}"
            )

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable representation including Cartesian points."""
        points: list[list[float]] = []
        dropouts: list[float] = []
        for ang, rng, inten in zip(self.angles_rad, self.ranges_m, self.intensities, strict=True):
            if rng is None:
                dropouts.append(round(ang, 4))
            else:
                points.append([
                    round(rng * math.cos(ang), 4),
                    round(rng * math.sin(ang), 4),
                    round(rng, 4),
                    round(inten, 3),
                ])
        return {
            "t_aligned_us": self.t_aligned_us,
            "module": self.module,
            "beam_count": len(self.angles_rad),
            "dropout_count": self.dropout_count,
            "dropout_angles_rad": dropouts,
            "max_range_m": self.max_range_m,
            "sector_mins_mm": {
                "left": self.sector_mins_mm[0],
                "front": self.sector_mins_mm[1],
                "right": self.sector_mins_mm[2],
            },
            "sector_valid_mask": self.sector_valid_mask,
            "points": points,
        }


@dataclass(frozen=True)
class RadarTarget:
    """One tracked target reported by an HLK-LD2450 24 GHz mmWave radar."""

    target_id: int
    x_m: float
    y_m: float
    speed_mps: float
    snr_db: float = 15.0

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable representation."""
        return {
            "target_id": self.target_id,
            "x_m": round(self.x_m, 4),
            "y_m": round(self.y_m, 4),
            "speed_mps": round(self.speed_mps, 4),
            "snr_db": round(self.snr_db, 2),
        }


@dataclass(frozen=True)
class RadarFrame:
    """Frame from an HLK-LD2450 radar (strictly at most 3 targets)."""

    t_aligned_us: int
    targets: tuple[RadarTarget, ...]
    module: str = "HLK-LD2450"
    max_range_m: float = 6.0
    fov_rad: float = math.radians(120.0)

    def __post_init__(self) -> None:
        if len(self.targets) > 3:
            raise ValueError(f"HLK-LD2450 reports at most 3 targets, got {len(self.targets)}")

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable representation."""
        return {
            "t_aligned_us": self.t_aligned_us,
            "module": self.module,
            "max_targets": 3,
            "max_range_m": self.max_range_m,
            "fov_deg": round(math.degrees(self.fov_rad), 1),
            "targets": [t.to_dict() for t in self.targets],
        }


@dataclass(frozen=True)
class ThermalIrFrame:
    """32x24 frame from an MLX90640 IR thermal camera (4-8 Hz, +-1.5 degC)."""

    t_aligned_us: int
    temps_c: tuple[tuple[float, ...], ...]
    width: int = 32
    height: int = 24
    module: str = "MLX90640"
    true_temps_c: tuple[tuple[float, ...], ...] | None = None
    emissivity_map: tuple[tuple[float, ...], ...] | None = None
    assumed_emissivity: float = 0.95
    accuracy_c: float = 1.5
    refresh_hz: float = 4.0

    def __post_init__(self) -> None:
        if len(self.temps_c) != self.height or any(len(row) != self.width for row in self.temps_c):
            raise ValueError(f"MLX90640 frame must be {self.height}x{self.width}")

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable representation."""
        flat = [v for row in self.temps_c for v in row]
        out: dict[str, Any] = {
            "t_aligned_us": self.t_aligned_us,
            "module": self.module,
            "width": self.width,
            "height": self.height,
            "refresh_hz": self.refresh_hz,
            "accuracy_c": self.accuracy_c,
            "assumed_emissivity": self.assumed_emissivity,
            "min_c": round(min(flat), 2) if flat else 0.0,
            "max_c": round(max(flat), 2) if flat else 0.0,
            "temps_c": [[round(v, 2) for v in row] for row in self.temps_c],
        }
        if self.true_temps_c is not None:
            out["true_temps_c"] = [[round(v, 2) for v in row] for row in self.true_temps_c]
        if self.emissivity_map is not None:
            out["emissivity_map"] = [[round(v, 2) for v in row] for row in self.emissivity_map]
        return out


@dataclass
class FusionSnapshot:
    """Complete perception + occupancy-grid snapshot for API and UI."""

    t_aligned_us: int
    mode: str
    isolated_channels: list[str]
    grid: dict[str, Any]
    sonar: list[dict[str, Any]]
    sonar_mounts: list[dict[str, Any]]
    lidar: dict[str, Any]
    radar: dict[str, Any]
    thermal_ir: dict[str, Any]
    scene_obstacles: list[dict[str, Any]]
    events: list[dict[str, Any]] = field(default_factory=list)
    mode_history: list[dict[str, Any]] = field(default_factory=list)
    metrics: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable dict for ``GET /api/fusion``."""
        return {
            "t_aligned_us": self.t_aligned_us,
            "mode": self.mode,
            "isolated_channels": list(self.isolated_channels),
            "grid": self.grid,
            "sonar": list(self.sonar),
            "sonar_mounts": list(self.sonar_mounts),
            "lidar": self.lidar,
            "radar": self.radar,
            "thermal_ir": self.thermal_ir,
            "scene_obstacles": list(self.scene_obstacles),
            "events": list(self.events),
            "mode_history": list(self.mode_history),
            "metrics": dict(self.metrics),
        }
