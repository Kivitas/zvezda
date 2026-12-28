"""Tests for Stage 5 proximity-ops scene and realistic sensor simulators."""
from __future__ import annotations

import math

import numpy as np
import pytest

from zvezda.fusion.models import LidarScan, RadarFrame, RadarTarget
from zvezda.sim.scene import Obstacle, Scene, default_prox_ops_scene, raycast_2d
from zvezda.sim.sensors import (
    Lidar2DSim,
    RadarLD2450Sim,
    ThermalCameraMLX90640Sim,
    UltrasonicArraySim,
)


def test_scene_raycast_and_motion() -> None:
    scene = default_prox_ops_scene()
    # Front ray should hit the warm Kapton cylinder around x ~ 0.78 m.
    hit = raycast_2d(scene, (0.0, 0.0), 0.0, max_range_m=4.0, t_s=0.0)
    assert hit is not None
    assert hit.obstacle.id == "kapton_target"
    assert 0.75 <= hit.distance_m <= 0.85
    assert 0.0 <= hit.incidence_rad <= math.pi * 0.5

    # Default arena includes bare metal, Kapton tape, dark surface, and moving target.
    by_id = {o.id: o for o in scene.obstacles}
    assert by_id["panel_front_left"].emissivity <= 0.20
    assert by_id["kapton_target"].emissivity >= 0.85
    assert by_id["dark_matte_box"].lidar_reflectivity <= 0.15
    assert by_id["moving_target"].is_moving

    # Moving target evolves deterministically and stays inside bounds over long runs.
    mover = by_id["moving_target"]
    p0 = mover.center_at(0.0)
    p1 = mover.center_at(1.0)
    assert p0 != p1
    p_late = mover.center_at(123.4)
    assert mover.motion_bounds is not None
    (x_lo, x_hi), (y_lo, y_hi) = mover.motion_bounds
    assert x_lo <= p_late[0] <= x_hi
    assert y_lo <= p_late[1] <= y_hi
    assert any(abs(v) > 0.0 for v in mover.velocity_at(123.4))


def test_ultrasonic_dead_zone_and_staggered_firing() -> None:
    close_scene = Scene(
        name="close_test",
        obstacles=[
            Obstacle(id="near_wall", shape="box", pos=(0.15, 0.0, 0.0), size=(0.04, 0.08, 0.30)),
            Obstacle(id="left_box", shape="box", pos=(0.80, 0.56, 0.0), size=(0.20, 0.20, 0.30)),
            Obstacle(id="right_box", shape="box", pos=(0.80, -0.56, 0.0), size=(0.20, 0.20, 0.30)),
        ],
    )
    sim = UltrasonicArraySim(close_scene, seed=7, slot_period_us=60_000, ghost_prob=0.0)

    # One full round-robin cycle of 3 staggered slots fires exactly one channel per slot.
    readings = sim.step(180_000)
    assert [r.channel for r in readings] == [0, 1, 2]
    assert [r.t_aligned_us for r in readings] == [60_000, 120_000, 180_000]
    # Center channel sees the 0.15 m obstacle inside JSN-SR04T 0.22 m dead zone.
    ch1 = readings[1]
    assert ch1.in_dead_zone is True
    assert ch1.valid is False
    assert ch1.range_m is None
    assert ch1.raw_echo_us == 0
    # Left and right channels remain valid.
    assert readings[0].valid is True and readings[0].range_m is not None
    assert readings[2].valid is True and readings[2].range_m is not None

    # Advancing by a single slot fires only 1 channel (no cross-talk).
    one = sim.step(240_000)
    assert len(one) == 1 and one[0].channel == 0


def test_ultrasonic_multipath_ghost_and_stuck_fault() -> None:
    angled_scene = Scene(
        name="ghost_scene",
        obstacles=[
            Obstacle(
                id="hard_angled",
                shape="box",
                pos=(0.90, 0.0, 0.0),
                size=(0.15, 0.80, 0.35),
                yaw_rad=0.60,
                acoustic_reflectivity=0.96,
            ),
        ],
    )
    sim = UltrasonicArraySim(angled_scene, seed=11, ghost_prob=1.0, range_noise_m=0.0)
    # Channel 1 points straight ahead onto the hard angled panel.
    r0 = sim.fire_next(60_000)
    assert r0.channel == 0
    r1 = sim.fire_next(120_000)
    assert r1.channel == 1
    assert r1.is_ghost is True
    assert r1.ghost_range_m is not None
    true_hit = raycast_2d(angled_scene, (0.0, 0.0), 0.0)
    assert true_hit is not None
    assert r1.ghost_range_m > true_hit.distance_m

    # Inject stuck-at fault on channel 1 and verify exact frozen output.
    sim.inject_stuck(1, 0.45)
    stuck_readings = [r for r in sim.step(1_000_000) if r.channel == 1]
    assert len(stuck_readings) >= 3
    assert all(r.stuck_fault is True for r in stuck_readings)
    assert all(r.range_m == pytest.approx(0.45) for r in stuck_readings)
    assert len({r.raw_echo_us for r in stuck_readings}) == 1

    # Clearing fault restores live varying readings.
    sim.clear_fault(1)
    live_readings = [r for r in sim.step(1_600_000) if r.channel == 1]
    assert live_readings and all(not r.stuck_fault for r in live_readings)


def test_lidar_dark_dropout_and_sector_mins() -> None:
    scene = default_prox_ops_scene()
    lidar = Lidar2DSim(scene, seed=21, scan_hz=7.5, num_beams=360, dropout_rate_base=0.0)
    scan = lidar.scan(0)
    assert len(scan.angles_rad) == 360
    assert scan.dropout_count > 0

    # Beams aimed at dark_matte_box (around atan2(-0.58, 0.76) ~ -37 deg) should drop out heavily.
    dark_ang = math.atan2(-0.58, 0.76)
    dark_hits = [
        rng for ang, rng in zip(scan.angles_rad, scan.ranges_m, strict=True)
        if abs(ang - dark_ang) < math.radians(6.0)
    ]
    assert dark_hits
    assert sum(1 for r in dark_hits if r is None) / len(dark_hits) >= 0.5

    # Front sector minimum detects kapton_target around 780 mm.
    left_mm, front_mm, right_mm = scan.sector_mins_mm
    assert 700 <= front_mm <= 900
    assert 0 < left_mm <= 6000
    assert 0 < right_mm <= 6000

    # Scan rate guard and period scheduling.
    with pytest.raises(ValueError):
        Lidar2DSim(scene, scan_hz=20.0)
    assert lidar.maybe_scan(0) is not None
    assert lidar.maybe_scan(50_000) is None
    assert lidar.maybe_scan(140_000) is not None


def test_radar_ld2450_three_target_cap_and_doppler() -> None:
    many_obstacles = [
        Obstacle(id=f"s{i}", shape="cylinder", pos=(0.6 + 0.2 * i, 0.05 * (i - 2), 0.0), size=(0.08, 0.08, 0.3))
        for i in range(6)
    ]
    many_obstacles.append(
        Obstacle(
            id="mover",
            shape="cylinder",
            pos=(1.5, 0.2, 0.0),
            size=(0.10, 0.10, 0.30),
            velocity=(-0.45, 0.0, 0.0),
        )
    )
    scene = Scene(name="crowded", obstacles=many_obstacles)
    radar = RadarLD2450Sim(scene, seed=5, speed_noise_mps=0.0, pos_noise_m=0.0)
    frame = radar.frame(0)
    assert frame.module == "HLK-LD2450"
    assert len(frame.targets) == 3  # Strictly capped at LD2450 limit of 3 targets.
    # Moving target is prioritized and carries negative approaching radial speed.
    assert any(t.speed_mps < -0.35 for t in frame.targets)

    # RadarFrame rejects more than 3 targets.
    with pytest.raises(ValueError):
        RadarFrame(
            t_aligned_us=0,
            targets=tuple(RadarTarget(i, 1.0, 0.0, 0.0) for i in range(4)),
        )


def test_mlx90640_resolution_rate_and_emissivity_error() -> None:
    scene = default_prox_ops_scene()
    ir = ThermalCameraMLX90640Sim(scene, seed=9, refresh_hz=4.0, assumed_emissivity=0.95)
    frame = ir.capture(0)
    assert frame.module == "MLX90640"
    assert frame.width == 32 and frame.height == 24
    assert len(frame.temps_c) == 24
    assert all(len(row) == 32 for row in frame.temps_c)
    assert frame.emissivity_map is not None and frame.true_temps_c is not None

    metal_errors = []
    kapton_errors = []
    for row in range(24):
        for col in range(32):
            eps = frame.emissivity_map[row][col]
            err = frame.temps_c[row][col] - frame.true_temps_c[row][col]
            if eps <= 0.20:
                metal_errors.append(err)
            elif 0.85 <= eps <= 0.90:
                kapton_errors.append(err)

    assert metal_errors, "expected bare metal pixels in FOV"
    assert kapton_errors, "expected Kapton-taped pixels in FOV"
    # Bare shiny metal at 42 degC reads far colder due to low emissivity (0.15).
    assert abs(float(np.mean(metal_errors))) > 10.0
    # Kapton-taped target tracks close to true temperature.
    assert abs(float(np.mean(kapton_errors))) < 3.0

    # Refresh rate enforced to realistic MLX90640 4-8 Hz range.
    with pytest.raises(ValueError):
        ThermalCameraMLX90640Sim(scene, refresh_hz=30.0)
    assert ir.maybe_capture(0) is not None
    assert ir.maybe_capture(100_000) is None
    assert ir.maybe_capture(260_000) is not None


def test_ultrasonic_inject_stuck_validation() -> None:
    sim = UltrasonicArraySim(default_prox_ops_scene(), seed=3, ghost_prob=0.0)
    for bad in (float("nan"), float("inf"), float("-inf"), -1.0, 4.01, 1e9):
        with pytest.raises(ValueError):
            sim.inject_stuck(1, bad)
    # Valid boundary values are accepted.
    assert sim.inject_stuck(1, 0.0) == 0.0
    assert sim.inject_stuck(1, 4.0) == 4.0


def test_lidar_sector_mins_empty_sentinel_and_valid_mask() -> None:
    angles = (math.radians(40.0), 0.0, math.radians(-40.0))
    all_none = (None, None, None)
    mins = Lidar2DSim.compute_sector_mins_mm(angles, all_none, max_range_m=6.0)
    assert mins == (0xFFFF, 0xFFFF, 0xFFFF)
    assert Lidar2DSim.compute_sector_valid_mask(mins) == 0

    # Partial sectors map to bits [2:0] = {right, front, left}.
    front_only = Lidar2DSim.compute_sector_mins_mm(angles, (None, 1.25, None), max_range_m=6.0)
    assert front_only == (0xFFFF, 1250, 0xFFFF)
    assert Lidar2DSim.compute_sector_valid_mask(front_only) == 0b010

    right_left = Lidar2DSim.compute_sector_mins_mm(angles, (2.0, None, 0.8), max_range_m=6.0)
    assert right_left == (2000, 0xFFFF, 800)
    assert Lidar2DSim.compute_sector_valid_mask(right_left) == 0b101

    # Non-finite beam ranges are treated as invalid rather than raising.
    nonfinite = Lidar2DSim.compute_sector_mins_mm(
        angles, (float("nan"), float("inf"), float("-inf")), max_range_m=6.0
    )
    assert nonfinite == (0xFFFF, 0xFFFF, 0xFFFF)
    assert Lidar2DSim.compute_sector_valid_mask(nonfinite) == 0

    scan_empty = LidarScan(
        t_aligned_us=0,
        angles_rad=angles,
        ranges_m=all_none,
        intensities=(0.0, 0.0, 0.0),
        dropout_count=3,
        sector_mins_mm=mins,
    )
    assert scan_empty.sector_valid_mask == 0
    assert scan_empty.to_dict()["sector_valid_mask"] == 0
    assert scan_empty.to_dict()["sector_mins_mm"] == {"left": 0xFFFF, "front": 0xFFFF, "right": 0xFFFF}

    # Invalid 3-bit mask raises ValueError.
    with pytest.raises(ValueError):
        LidarScan(
            t_aligned_us=0,
            angles_rad=angles,
            ranges_m=all_none,
            intensities=(0.0, 0.0, 0.0),
            dropout_count=3,
            sector_mins_mm=mins,
            sector_valid_mask=0x8,
        )
