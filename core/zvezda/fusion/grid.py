"""2D Bayesian log-odds occupancy grid fusion (Stage 5).

Grid coordinates:
    * Square grid of ``size x size`` cells spanning ``[-extent_m, +extent_m]``
      along both ``x`` (forward, columns) and ``y`` (left, rows).
    * Per-sensor log-odds maps are kept separate for ``lidar``, ``sonar``
      (broken down further by ultrasonic channel so isolated channels are
      cleanly excluded), and ``radar``.
    * Fused probability: ``p = sigmoid(L_lidar + L_sonar_active + L_radar)``.
    * Confidence: normalized evidence strength ``clip(sum(|L_s|) / 4.5, 0, 1)``.
    * Disagreement: max pairwise ``|p_i - p_j|`` across active non-isolated
      sensors that have meaningful evidence at each cell (``|L_s| >= 0.25``).
    * Blind spots: sonar dead zone (``r < sonar_min_range_m``), unilluminated
      cells (``confidence < 0.08``), or cells flagged by LiDAR dropouts.
"""
from __future__ import annotations

import math
from typing import Any

import numpy as np

from zvezda.fusion.models import LidarScan, RadarFrame, SonarReading


def _sigmoid(x: np.ndarray) -> np.ndarray:
    """Numerically stable logistic sigmoid."""
    clipped = np.clip(x, -20.0, 20.0)
    return 1.0 / (1.0 + np.exp(-clipped))


class OccupancyGrid2D:
    """Bayesian log-odds 2D occupancy grid fusing LiDAR, sonar, and radar."""

    def __init__(
        self,
        *,
        size: int = 48,
        extent_m: float = 2.0,
        sonar_min_range_m: float = 0.22,
        sonar_channels: tuple[int, ...] = (0, 1, 2),
        l_min: float = -4.0,
        l_max: float = 4.0,
        obs_threshold: float = 0.25,
    ) -> None:
        self.size = int(size)
        self.extent_m = float(extent_m)
        self.resolution_m = (2.0 * self.extent_m) / self.size
        self.sonar_min_range_m = float(sonar_min_range_m)
        self.sonar_channels = tuple(sonar_channels)
        self.l_min = float(l_min)
        self.l_max = float(l_max)
        self.obs_threshold = float(obs_threshold)

        centers = np.linspace(
            -self.extent_m + self.resolution_m * 0.5,
            self.extent_m - self.resolution_m * 0.5,
            self.size,
        )
        grid_x, grid_y = np.meshgrid(centers, centers)
        self._dist_grid = np.hypot(grid_x, grid_y)
        self._dead_zone_mask = self._dist_grid < self.sonar_min_range_m

        self._lidar_l = np.zeros((self.size, self.size), dtype=np.float64)
        self._radar_l = np.zeros((self.size, self.size), dtype=np.float64)
        self._sonar_ch_l: dict[int, np.ndarray] = {
            ch: np.zeros((self.size, self.size), dtype=np.float64) for ch in self.sonar_channels
        }
        self._isolated_sonar: set[int] = set()
        self._lidar_dropout_mask = np.zeros((self.size, self.size), dtype=bool)
        self._last_dropout_angles: list[float] = []

    def reset(self) -> None:
        """Clear all accumulated log-odds maps and isolations."""
        self._lidar_l.fill(0.0)
        self._radar_l.fill(0.0)
        for buf in self._sonar_ch_l.values():
            buf.fill(0.0)
        self._isolated_sonar.clear()
        self._lidar_dropout_mask.fill(False)
        self._last_dropout_angles.clear()

    def set_sonar_isolated(self, channel: int, isolated: bool) -> None:
        """Exclude or re-include a sonar channel from active fusion.

        Clearing the channel's log-odds buffer on isolation ensures stale stuck
        returns do not immediately leak back when the channel is re-enabled.
        """
        if isolated:
            self._isolated_sonar.add(channel)
            if channel in self._sonar_ch_l:
                self._sonar_ch_l[channel].fill(0.0)
        else:
            self._isolated_sonar.discard(channel)

    @property
    def isolated_sonar_channels(self) -> frozenset[int]:
        """Currently excluded ultrasonic channel indices."""
        return frozenset(self._isolated_sonar)

    def _xy_to_rc(self, x_m: np.ndarray | float, y_m: np.ndarray | float) -> tuple[Any, Any, Any]:
        """Map world ``(x, y)`` metres to grid ``(row, col, in_bounds_mask)``."""
        col = np.floor((np.asarray(x_m) + self.extent_m) / self.resolution_m).astype(np.int64)
        row = np.floor((np.asarray(y_m) + self.extent_m) / self.resolution_m).astype(np.int64)
        mask = (row >= 0) & (row < self.size) & (col >= 0) & (col < self.size)
        return row, col, mask

    def _apply_ray_update(
        self,
        layer: np.ndarray,
        angle_rad: float,
        hit_range_m: float,
        *,
        l_free: float,
        l_occ: float,
        start_m: float = 0.05,
        mark_hit: bool = True,
    ) -> None:
        """Update one sensor's log-odds layer along a single ray."""
        if not math.isfinite(hit_range_m) or not math.isfinite(angle_rad):
            return
        max_extent_diag = self.extent_m * math.sqrt(2.0)
        clamped_range = max(0.0, min(hit_range_m, max_extent_diag))
        step = self.resolution_m * 0.55
        max_free = min(max_extent_diag, max(start_m, clamped_range - self.resolution_m * 0.65))
        cos_a = math.cos(angle_rad)
        sin_a = math.sin(angle_rad)
        if max_free > start_m:
            n_steps = max(2, int((max_free - start_m) / step) + 1)
            dists = np.linspace(start_m, max_free, n_steps)
            rows, cols, ok = self._xy_to_rc(dists * cos_a, dists * sin_a)
            if np.any(ok):
                unique_rc = np.unique(rows[ok] * self.size + cols[ok])
                layer.flat[unique_rc] += l_free

        if mark_hit and 0.0 <= hit_range_m <= max_extent_diag:
            r, c, ok = self._xy_to_rc(hit_range_m * cos_a, hit_range_m * sin_a)
            if bool(ok):
                layer[int(r), int(c)] += l_occ

    def update_lidar(self, scan: LidarScan, *, decay: float = 0.88) -> None:
        """Fuse one RPLIDAR A1-class 2D scan into the LiDAR log-odds layer."""
        self._lidar_l *= decay
        self._lidar_dropout_mask.fill(False)
        self._last_dropout_angles.clear()

        size = self.size
        extent = self.extent_m
        inv_res = 1.0 / self.resolution_m
        step = self.resolution_m * 0.55
        start_m = 0.10

        max_extent_diag = self.extent_m * math.sqrt(2.0)
        valid_angs: list[float] = []
        valid_rngs: list[float] = []
        drop_angs: list[float] = []
        for ang, rng in zip(scan.angles_rad, scan.ranges_m, strict=True):
            if rng is None or not math.isfinite(rng):
                drop_angs.append(ang)
            else:
                valid_angs.append(ang)
                valid_rngs.append(rng)

        if drop_angs:
            self._last_dropout_angles.extend(drop_angs)
            d_ang = np.asarray(drop_angs, dtype=np.float64)[:, None]
            d_dist = np.linspace(0.35, min(1.6, extent), 10)[None, :]
            cols = np.floor((d_dist * np.cos(d_ang) + extent) * inv_res).astype(np.int64)
            rows = np.floor((d_dist * np.sin(d_ang) + extent) * inv_res).astype(np.int64)
            ok = (rows >= 0) & (rows < size) & (cols >= 0) & (cols < size)
            self._lidar_dropout_mask[rows[ok], cols[ok]] = True

        if valid_rngs:
            ang_arr = np.asarray(valid_angs, dtype=np.float64)
            rng_arr = np.asarray(valid_rngs, dtype=np.float64)
            cos_a = np.cos(ang_arr)
            sin_a = np.sin(ang_arr)

            max_free = np.minimum(max_extent_diag, np.maximum(start_m, rng_arr - self.resolution_m * 0.65))
            max_dist = float(np.max(max_free))
            if max_dist > start_m:
                n_steps = max(2, int((max_dist - start_m) / step) + 1)
                t_frac = np.linspace(0.0, 1.0, n_steps)[None, :]
                dists = start_m + (max_free[:, None] - start_m) * t_frac
                cols = np.floor((dists * cos_a[:, None] + extent) * inv_res).astype(np.int64)
                rows = np.floor((dists * sin_a[:, None] + extent) * inv_res).astype(np.int64)
                ok = (rows >= 0) & (rows < size) & (cols >= 0) & (cols < size) & (max_free[:, None] > start_m)
                if np.any(ok):
                    flat = rows[ok] * size + cols[ok]
                    # Cap per-scan free update per cell to avoid angular-density bias near origin.
                    self._lidar_l.flat[np.unique(flat)] += -0.42

            in_diag = (rng_arr >= 0.0) & (rng_arr <= max_extent_diag)
            if np.any(in_diag):
                hc = np.floor((rng_arr[in_diag] * cos_a[in_diag] + extent) * inv_res).astype(np.int64)
                hr = np.floor((rng_arr[in_diag] * sin_a[in_diag] + extent) * inv_res).astype(np.int64)
                hok = (hr >= 0) & (hr < size) & (hc >= 0) & (hc < size)
                if np.any(hok):
                    np.add.at(self._lidar_l, (hr[hok], hc[hok]), 1.05)

        np.clip(self._lidar_l, self.l_min, self.l_max, out=self._lidar_l)

    def update_sonar(self, reading: SonarReading, *, decay: float = 0.90) -> None:
        """Fuse one ultrasonic ping unless its channel is currently isolated."""
        ch = reading.channel
        if ch not in self._sonar_ch_l:
            self._sonar_ch_l[ch] = np.zeros((self.size, self.size), dtype=np.float64)
        if ch in self._isolated_sonar:
            return

        layer = self._sonar_ch_l[ch]
        layer *= decay
        if (
            not reading.valid
            or reading.range_m is None
            or reading.in_dead_zone
            or not math.isfinite(reading.range_m)
            or not math.isfinite(reading.mount_angle_rad)
            or not math.isfinite(reading.fov_rad)
        ):
            return

        # Wide 30 deg cone smeared across 7 rays to capture sonar angular uncertainty.
        # Deduplicate free and hit cells across the cone to avoid near-field density bias.
        n_rays = 7
        half_fov = reading.fov_rad * 0.5
        max_extent_diag = self.extent_m * math.sqrt(2.0)
        start_m = self.sonar_min_range_m
        clamped_range = max(0.0, min(reading.range_m, max_extent_diag))
        step = self.resolution_m * 0.55
        max_free = min(max_extent_diag, max(start_m, clamped_range - self.resolution_m * 0.65))

        free_cells: list[np.ndarray] = []
        hit_cells: list[int] = []
        for i in range(n_rays):
            ang = reading.mount_angle_rad - half_fov + (reading.fov_rad * i) / (n_rays - 1)
            cos_a = math.cos(ang)
            sin_a = math.sin(ang)
            if max_free > start_m:
                n_steps = max(2, int((max_free - start_m) / step) + 1)
                dists = np.linspace(start_m, max_free, n_steps)
                rows, cols, ok = self._xy_to_rc(dists * cos_a, dists * sin_a)
                if np.any(ok):
                    free_cells.append(rows[ok] * self.size + cols[ok])
            if 0.0 <= reading.range_m <= max_extent_diag:
                r, c, ok = self._xy_to_rc(reading.range_m * cos_a, reading.range_m * sin_a)
                if bool(ok):
                    hit_cells.append(int(r) * self.size + int(c))

        if free_cells:
            layer.flat[np.unique(np.concatenate(free_cells))] += -0.26
        if hit_cells:
            layer.flat[np.unique(np.asarray(hit_cells, dtype=np.int64))] += 0.68
        np.clip(layer, self.l_min, self.l_max, out=layer)

    def update_radar(self, frame: RadarFrame, *, decay: float = 0.85) -> None:
        """Fuse up to 3 HLK-LD2450 target detections into the radar layer."""
        self._radar_l *= decay
        for target in frame.targets:
            if not (math.isfinite(target.x_m) and math.isfinite(target.y_m)):
                continue
            rng = math.hypot(target.x_m, target.y_m)
            if rng < 0.05:
                continue
            ang = math.atan2(target.y_m, target.x_m)
            # Clear lightly along line of sight to the target (never the whole FOV).
            self._apply_ray_update(
                self._radar_l,
                ang,
                rng,
                l_free=-0.24,
                l_occ=0.0,
                start_m=0.15,
                mark_hit=False,
            )
            # Stamp compact target disk matching LD2450 coarse range/angle cell.
            r_c, c_c, ok = self._xy_to_rc(target.x_m, target.y_m)
            if bool(ok):
                rr, cc = int(r_c), int(c_c)
                for dr in (-1, 0, 1):
                    for dc in (-1, 0, 1):
                        nr, nc = rr + dr, cc + dc
                        if 0 <= nr < self.size and 0 <= nc < self.size:
                            weight = 1.0 if (dr == 0 and dc == 0) else 0.45
                            self._radar_l[nr, nc] += 1.05 * weight
        np.clip(self._radar_l, self.l_min, self.l_max, out=self._radar_l)

    def active_sonar_log_odds(self) -> np.ndarray:
        """Sum log-odds across all non-isolated ultrasonic channels."""
        total = np.zeros((self.size, self.size), dtype=np.float64)
        for ch, buf in self._sonar_ch_l.items():
            if ch not in self._isolated_sonar:
                total += buf
        return np.clip(total, self.l_min, self.l_max)

    def compute_layers(self) -> dict[str, np.ndarray]:
        """Compute fused probability, per-sensor maps, confidence, blind spots, and disagreement."""
        l_lidar = self._lidar_l
        l_sonar = self.active_sonar_log_odds()
        l_radar = self._radar_l

        l_fused = np.clip(l_lidar + l_sonar + l_radar, -6.0, 6.0)
        p_fused = _sigmoid(l_fused)
        p_lidar = _sigmoid(l_lidar)
        p_sonar = _sigmoid(l_sonar)
        p_radar = _sigmoid(l_radar)

        evidence = np.abs(l_lidar) + np.abs(l_sonar) + np.abs(l_radar)
        confidence = np.clip(evidence / 4.5, 0.0, 1.0)

        # Max pairwise discrepancy among active sensors with real evidence at each cell.
        sensor_pairs = (
            (l_lidar, p_lidar),
            (l_sonar, p_sonar),
            (l_radar, p_radar),
        )
        disagreement = np.zeros((self.size, self.size), dtype=np.float64)
        for i in range(len(sensor_pairs)):
            li, pi = sensor_pairs[i]
            obs_i = np.abs(li) >= self.obs_threshold
            for j in range(i + 1, len(sensor_pairs)):
                lj, pj = sensor_pairs[j]
                both = obs_i & (np.abs(lj) >= self.obs_threshold)
                diff = np.abs(pi - pj)
                disagreement = np.where(both & (diff > disagreement), diff, disagreement)

        unilluminated = confidence < 0.08
        dropout_unconfirmed = self._lidar_dropout_mask & (np.abs(l_lidar) < self.obs_threshold)
        blind_spots = self._dead_zone_mask | unilluminated | dropout_unconfirmed

        return {
            "fused": p_fused,
            "lidar": p_lidar,
            "sonar": p_sonar,
            "radar": p_radar,
            "confidence": confidence,
            "disagreement": disagreement,
            "blind_spots": blind_spots,
            "dead_zone": self._dead_zone_mask,
            "dropout_unconfirmed": dropout_unconfirmed,
        }

    def max_disagreement(self) -> float:
        """Return peak cross-sensor disagreement across the entire grid."""
        return float(np.max(self.compute_layers()["disagreement"]))

    def max_disagreement_in_region(self, angle_rad: float, range_m: float, radius_m: float = 0.22) -> float:
        """Return peak disagreement near ``(range_m * cos(a), range_m * sin(a))``."""
        tx = range_m * math.cos(angle_rad)
        ty = range_m * math.sin(angle_rad)
        centers = np.linspace(
            -self.extent_m + self.resolution_m * 0.5,
            self.extent_m - self.resolution_m * 0.5,
            self.size,
        )
        gx, gy = np.meshgrid(centers, centers)
        mask = np.hypot(gx - tx, gy - ty) <= radius_m
        if not np.any(mask):
            return 0.0
        dis = self.compute_layers()["disagreement"]
        return float(np.max(dis[mask]))

    def mean_disagreement_in_annulus(self, angle_rad: float, range_m: float, radius_m: float = 0.22) -> float:
        """Return mean disagreement near ``(range_m * cos(a), range_m * sin(a))``."""
        tx = range_m * math.cos(angle_rad)
        ty = range_m * math.sin(angle_rad)
        centers = np.linspace(
            -self.extent_m + self.resolution_m * 0.5,
            self.extent_m - self.resolution_m * 0.5,
            self.size,
        )
        gx, gy = np.meshgrid(centers, centers)
        mask = np.hypot(gx - tx, gy - ty) <= radius_m
        if not np.any(mask):
            return 0.0
        dis = self.compute_layers()["disagreement"]
        return float(np.mean(dis[mask]))

    def to_dict(self) -> dict[str, Any]:
        """Serialize grid layers as compact rounded lists for ``GET /api/fusion``."""
        layers = self.compute_layers()

        def _round_grid(arr: np.ndarray) -> list[list[float]]:
            return np.round(arr, 3).tolist()

        return {
            "size": self.size,
            "extent_m": self.extent_m,
            "resolution_m": round(self.resolution_m, 4),
            "origin_m": [-self.extent_m, -self.extent_m],
            "sonar_dead_zone_m": self.sonar_min_range_m,
            "isolated_sonar_channels": sorted(self._isolated_sonar),
            "fused": _round_grid(layers["fused"]),
            "sensors": {
                "lidar": _round_grid(layers["lidar"]),
                "sonar": _round_grid(layers["sonar"]),
                "radar": _round_grid(layers["radar"]),
            },
            "confidence": _round_grid(layers["confidence"]),
            "disagreement": _round_grid(layers["disagreement"]),
            "blind_spots": layers["blind_spots"].astype(int).tolist(),
            "stats": {
                "max_disagreement": round(float(np.max(layers["disagreement"])), 4),
                "mean_confidence": round(float(np.mean(layers["confidence"])), 4),
                "blind_spot_cells": int(np.sum(layers["blind_spots"])),
                "dead_zone_cells": int(np.sum(layers["dead_zone"])),
                "dropout_cells": int(np.sum(layers["dropout_unconfirmed"])),
                "occupied_cells": int(np.sum(layers["fused"] >= 0.65)),
                "free_cells": int(np.sum(layers["fused"] <= 0.35)),
            },
        }
