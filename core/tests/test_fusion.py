"""Tests for OccupancyGrid2D, FusionStage L0/L1 sonar FDIR, scenario, and /api/fusion."""
from __future__ import annotations

import math
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import pytest
from fastapi.testclient import TestClient

from zvezda.api.app import create_app
from zvezda.fdir.modes import IllegalTransition, ModeMachine
from zvezda.fusion import FusionStage, OccupancyGrid2D
from zvezda.fusion.models import LidarScan, SonarReading
from zvezda.messages import Mode
from zvezda.sim.scenario import Scenario, list_scenarios, load_scenario


def test_occupancy_grid_isolation_reduces_disagreement() -> None:
    grid = OccupancyGrid2D(size=48, extent_m=2.0, sonar_min_range_m=0.22)
    # Build nominal stage just to grab a clean LiDAR scan seeing free space at 0.45 m straight ahead.
    stage = FusionStage(seed=42, ghost_prob=0.0)
    scan = stage.lidar.scan(0)
    for _ in range(4):
        grid.update_lidar(scan)

    # Inject repeated conflicting sonar ch 1 readings claiming an obstacle at 0.45 m.
    fake_ping = SonarReading(
        t_aligned_us=60_000,
        channel=1,
        mount_angle_rad=0.0,
        fov_rad=math.radians(30.0),
        range_m=0.45,
        raw_echo_us=2624,
        valid=True,
        stuck_fault=True,
    )
    for _ in range(4):
        grid.update_sonar(fake_ping)

    layers = grid.compute_layers()
    assert layers["fused"].shape == (48, 48)
    assert np.all((layers["confidence"] >= 0.0) & (layers["confidence"] <= 1.0))
    assert np.all((layers["disagreement"] >= 0.0) & (layers["disagreement"] <= 1.0))
    assert bool(layers["dead_zone"][24, 24]) is True  # Center cell inside 0.22 m sonar dead zone.
    assert bool(layers["blind_spots"][24, 24]) is True

    peak_before = grid.max_disagreement_in_region(0.0, 0.45, radius_m=0.18)
    mean_before = grid.mean_disagreement_in_annulus(0.0, 0.45, radius_m=0.18)
    assert peak_before > 0.70
    assert mean_before > 0.20

    # Isolating channel 1 immediately removes its stuck evidence and disagreement collapses.
    grid.set_sonar_isolated(1, True)
    peak_after = grid.max_disagreement_in_region(0.0, 0.45, radius_m=0.18)
    mean_after = grid.mean_disagreement_in_annulus(0.0, 0.45, radius_m=0.18)
    assert peak_after < peak_before * 0.25
    assert mean_after < mean_before * 0.25


def test_fusion_stage_determinism() -> None:
    s1 = FusionStage(seed=99, ghost_prob=0.2)
    s2 = FusionStage(seed=99, ghost_prob=0.2)
    for _ in range(6):
        snap1 = s1.step(0.18).to_dict()
        snap2 = s2.step(0.18).to_dict()
    assert snap1 == snap2


def test_fusion_stage_stuck_l0_l1_degraded_and_recovery() -> None:
    stage = FusionStage(seed=42, stuck_n=5, re_enable_n=5, ghost_prob=0.0)

    # Warm up nominal fusion so LiDAR/radar see free space at 0.45 m straight ahead.
    for _ in range(4):
        snap = stage.step(0.18)
    assert stage.mode is Mode.NOMINAL
    assert snap.isolated_channels == []

    # Inject stuck-at fault on front sonar channel 1 at 0.45 m (kapton_target is ~0.78 m away).
    stage.inject_sonar_fault(1, 0.45)

    # After 4 cycles (4 stuck samples on ch 1), still NOMINAL and disagreement has spiked at 0.45 m.
    for _ in range(4):
        stage.step(0.18)
    assert stage.mode is Mode.NOMINAL
    assert stage.isolated_channels == []
    peak_spike = stage.grid.max_disagreement_in_region(0.0, 0.45, radius_m=0.18)
    mean_spike = stage.grid.mean_disagreement_in_annulus(0.0, 0.45, radius_m=0.18)
    assert peak_spike > 0.70
    assert mean_spike > 0.25

    # 5th stuck sample triggers L0 PLAUS_STUCK -> L1 FDIR_ISOLATE -> DEGRADED -> exclusion.
    snap_iso = stage.step(0.18)
    assert stage.mode is Mode.DEGRADED
    assert snap_iso.mode == "DEGRADED"
    assert snap_iso.isolated_channels == ["sonar.1"]
    peak_after_iso = stage.grid.max_disagreement_in_region(0.0, 0.45, radius_m=0.18)
    mean_after_iso = stage.grid.mean_disagreement_in_annulus(0.0, 0.45, radius_m=0.18)
    assert peak_after_iso < peak_spike * 0.50
    assert peak_after_iso < 0.40
    assert mean_after_iso < mean_spike * 0.55
    # Excluded sonar channel 1 contributes neutral log-odds (p = 0.5) at the stuck arc.
    r_chk, c_chk, _ = stage.grid._xy_to_rc(0.45, 0.0)
    assert snap_iso.grid["sensors"]["sonar"][int(r_chk)][int(c_chk)] == 0.5

    step_events = [e.payload for e in stage.last_step_events]
    event_codes = [(getattr(p, "code", None), getattr(p, "level", None)) for p in step_events]
    assert ("PLAUS_STUCK", "L0") in event_codes
    assert ("FDIR_ISOLATE", "L1") in event_codes
    assert any(p.TYPE == "mode" and p.from_mode is Mode.NOMINAL and p.to_mode is Mode.DEGRADED for p in step_events)

    # Fault still active: stays isolated in DEGRADED.
    for _ in range(3):
        stage.step(0.18)
    assert stage.mode is Mode.DEGRADED
    assert stage.isolated_channels == ["sonar.1"]

    # Clear fault and feed 4 valid changing cycles -> still isolated (needs 5).
    stage.clear_sonar_fault(1)
    for _ in range(4):
        stage.step(0.18)
    assert stage.mode is Mode.DEGRADED
    assert stage.isolated_channels == ["sonar.1"]

    # 5th good changing sample recovers and transitions DEGRADED -> NOMINAL.
    snap_rec = stage.step(0.18)
    assert stage.mode is Mode.NOMINAL
    assert snap_rec.mode == "NOMINAL"
    assert snap_rec.isolated_channels == []
    rec_payloads = [e.payload for e in stage.last_step_events]
    assert any(getattr(p, "code", None) == "FDIR_RECOVER" for p in rec_payloads)
    assert any(p.TYPE == "mode" and p.from_mode is Mode.DEGRADED and p.to_mode is Mode.NOMINAL for p in rec_payloads)


def test_sonar_stuck_scenario_loads_cleanly() -> None:
    sc = load_scenario("sonar_stuck")
    assert sc.id == "sonar_stuck"
    assert sc.kind == "fusion"
    assert sc.events == ()
    assert all(s.id != "sonar_stuck" for s in list_scenarios())
    assert any(s.id == "sonar_stuck" for s in list_scenarios(kind=None))
    assert any(s.id == "sonar_stuck" for s in list_scenarios(kind="fusion"))
    with pytest.raises(ValueError, match="cannot define thermal Plant events"):
        Scenario.from_dict(
            {
                "id": "bad_fusion",
                "kind": "fusion",
                "events": [{"t_s": 1, "action": "inject", "fault": "sensor_stuck", "target": "mcu"}],
            }
        )


def test_api_fusion_and_fault_endpoints() -> None:
    app = create_app(autostart=None, record=False, run_background=False)
    with TestClient(app) as client:
        # Step=1 returns complete fusion snapshot.
        r = client.get("/api/fusion?step=1")
        assert r.status_code == 200
        snap = r.json()
        assert snap["mode"] == "NOMINAL"
        assert snap["isolated_channels"] == []
        assert len(snap["grid"]["fused"]) == 48
        assert len(snap["grid"]["confidence"]) == 48
        assert len(snap["grid"]["disagreement"]) == 48
        assert len(snap["grid"]["blind_spots"]) == 48
        assert set(snap["grid"]["sensors"]) == {"lidar", "sonar", "radar"}
        assert len(snap["sonar"]) == 3
        assert snap["radar"]["module"] == "HLK-LD2450"
        assert len(snap["radar"]["targets"]) <= 3
        assert snap["thermal_ir"]["width"] == 32 and snap["thermal_ir"]["height"] == 24

        # Step=0 reads without advancing time.
        t0 = snap["t_aligned_us"]
        assert client.get("/api/fusion?step=0").json()["t_aligned_us"] == t0

        # Invalid fault inputs return proper errors.
        assert client.post("/api/fusion/fault", json={"channel": 1, "action": "bogus"}).status_code == 400
        assert client.post("/api/fusion/fault", json={"channel": 5, "action": "inject"}).status_code == 422

        # Inject stuck-at fault on channel 1 and step until isolated.
        inj = client.post(
            "/api/fusion/fault",
            json={"channel": 1, "stuck_m": 0.45, "action": "inject"},
        )
        assert inj.status_code == 200
        inj_body = inj.json()
        assert inj_body["emitted_events"][0]["payload"]["code"] == "FAULT_INJECTED"

        iso = client.get("/api/fusion?step=5").json()
        assert iso["mode"] == "DEGRADED"
        assert iso["isolated_channels"] == ["sonar.1"]
        codes = {e["payload"]["code"] for e in iso["events"] if e["type"] == "event"}
        assert {"PLAUS_STUCK", "FDIR_ISOLATE"} <= codes

        # Clear fault and step until recovered (5 good cycles; allow 1 extra margin for quantization).
        clr = client.post(
            "/api/fusion/fault",
            json={"channel": 1, "stuck_m": None, "action": "clear"},
        )
        assert clr.status_code == 200
        assert clr.json()["emitted_events"][0]["payload"]["code"] == "FAULT_CLEARED"

        rec = client.get("/api/fusion?step=6").json()
        assert rec["mode"] == "NOMINAL"
        assert rec["isolated_channels"] == []
        rec_codes = {e["payload"]["code"] for e in rec["events"] if e["type"] == "event"}
        assert "FDIR_RECOVER" in rec_codes


def test_api_fusion_fault_validation_and_echo() -> None:
    app = create_app(autostart=None, record=False, run_background=False)
    with TestClient(app) as client:
        for raw in (
            '{"channel": 1, "stuck_m": NaN, "action": "inject"}',
            '{"channel": 1, "stuck_m": Infinity, "action": "inject"}',
            '{"channel": 1, "stuck_m": -Infinity, "action": "inject"}',
            '{"channel": 1, "stuck_m": -1.0, "action": "inject"}',
            '{"channel": 1, "stuck_m": 1e9, "action": "inject"}',
        ):
            res = client.post(
                "/api/fusion/fault",
                content=raw,
                headers={"Content-Type": "application/json"},
            )
            assert res.status_code == 422, f"expected 422 for {raw}, got {res.status_code}: {res.text}"

        # Injecting with stuck_m=None echoes the actual frozen range, not null.
        inj = client.post("/api/fusion/fault", json={"channel": 1, "stuck_m": None, "action": "inject"})
        assert inj.status_code == 200
        body = inj.json()
        assert isinstance(body["stuck_m"], float)
        assert math.isfinite(body["stuck_m"]) and 0.0 <= body["stuck_m"] <= 4.0

        clr = client.post("/api/fusion/fault", json={"channel": 1, "action": "clear"})
        assert clr.status_code == 200
        assert clr.json()["stuck_m"] is None


def test_api_fusion_concurrent_access() -> None:
    app = create_app(autostart=None, record=False, run_background=False)
    with TestClient(app) as client:

        def worker(idx: int) -> tuple[int, str]:
            if idx % 3 == 0:
                action = "inject" if (idx // 3) % 2 == 0 else "clear"
                payload = {"channel": 1, "stuck_m": 0.45 if action == "inject" else None, "action": action}
                r = client.post("/api/fusion/fault", json=payload)
                return r.status_code, r.json()["snapshot"]["mode"]
            r = client.get("/api/fusion?step=1")
            return r.status_code, r.json()["mode"]

        with ThreadPoolExecutor(max_workers=8) as pool:
            results = list(pool.map(worker, range(48)))
        assert len(results) == 48
        assert all(code == 200 for code, _ in results)
        assert all(mode in {"NOMINAL", "DEGRADED"} for _, mode in results)


def test_api_scenarios_rejects_fusion_only_with_409() -> None:
    app = create_app(autostart=None, record=False, run_background=False)
    with TestClient(app) as client:
        listed = client.get("/api/scenarios")
        assert listed.status_code == 200
        assert all(s["id"] != "sonar_stuck" for s in listed.json())

        run = client.post("/api/scenarios/sonar_stuck/run", json={})
        assert run.status_code == 409
        assert "Perception-only" in run.json()["detail"]
        assert "/api/fusion" in run.json()["detail"]


def test_mode_machine_recover_degraded_semantics() -> None:
    m = ModeMachine()
    m.mode = Mode.DEGRADED
    with pytest.raises(IllegalTransition):
        m.transition(Mode.NOMINAL, "auto_disallowed", 10)
    with pytest.raises(IllegalTransition):
        m.recover_degraded("breach", 10, breach_active=True)
    env = m.recover_degraded("sonar.1 good", 20)
    assert env.payload.from_mode is Mode.DEGRADED and env.payload.to_mode is Mode.NOMINAL
    assert m.mode is Mode.NOMINAL

    for strict_mode in (Mode.BOOT, Mode.NOMINAL, Mode.SAFE, Mode.SURVIVAL):
        m.mode = strict_mode
        with pytest.raises(IllegalTransition):
            m.recover_degraded("nope", 30)
    for strict_mode in (Mode.SAFE, Mode.SURVIVAL):
        m.mode = strict_mode
        with pytest.raises(IllegalTransition):
            m.transition(Mode.NOMINAL, "nope", 40, allow_auto_degraded_recover=True)


def test_fusion_stage_invalid_reading_resets_stuck_count() -> None:
    stage = FusionStage(seed=42, stuck_n=5, ghost_prob=0.0)
    for i in range(4):
        stage._check_sonar_l0_and_fdir(
            SonarReading(
                t_aligned_us=(i + 1) * 60_000,
                channel=1,
                mount_angle_rad=0.0,
                fov_rad=math.radians(30.0),
                range_m=0.50,
                raw_echo_us=2915,
                valid=True,
            )
        )
    assert stage._stuck_count[1] == 4

    # One dead-zone / invalid reading breaks the consecutive run.
    stage._check_sonar_l0_and_fdir(
        SonarReading(
            t_aligned_us=300_000,
            channel=1,
            mount_angle_rad=0.0,
            fov_rad=math.radians(30.0),
            range_m=None,
            raw_echo_us=0,
            valid=False,
            in_dead_zone=True,
        )
    )
    assert stage._stuck_count[1] == 0
    assert stage._prev_range[1] is None

    # First valid 0.50 m after the invalid reading must NOT fire PLAUS_STUCK.
    emitted = stage._check_sonar_l0_and_fdir(
        SonarReading(
            t_aligned_us=360_000,
            channel=1,
            mount_angle_rad=0.0,
            fov_rad=math.radians(30.0),
            range_m=0.50,
            raw_echo_us=2915,
            valid=True,
        )
    )
    assert emitted == []
    assert stage._stuck_count[1] == 1
    assert stage.mode is Mode.NOMINAL


def test_occupancy_grid_clamps_huge_and_nonfinite_ranges() -> None:
    grid = OccupancyGrid2D(size=24, extent_m=2.0)
    layer = np.zeros((24, 24), dtype=np.float64)
    for rng in (1e9, float("nan"), float("inf"), float("-inf")):
        grid._apply_ray_update(layer, 0.0, rng, l_free=-0.2, l_occ=0.6)
    assert np.all(np.isfinite(layer))

    huge_scan = LidarScan(
        t_aligned_us=0,
        angles_rad=(0.0, 0.5, 1.0, 1.5),
        ranges_m=(1e9, float("nan"), float("inf"), 1.0),
        intensities=(0.5, 0.0, 0.0, 0.5),
        dropout_count=2,
        sector_mins_mm=(1000, 0xFFFF, 0xFFFF),
    )
    grid.update_lidar(huge_scan)
    assert np.all(np.isfinite(grid.compute_layers()["fused"]))
