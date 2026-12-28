"""Regression tests for Phase 5 Wave 5B Domain 1 hardening fixes."""
from __future__ import annotations

import gc
import math
import warnings

import numpy as np
import pytest
import yaml

from zvezda.anomaly.detectors import Cusum, Ewma
from zvezda.anomaly.metrics import _cusum_alarm_idx, _whiten, poisson_upper
from zvezda.anomaly.plausibility import RateCheck
from zvezda.anomaly.whitening import PeriodicBaseline, Whitener
from zvezda.autopsy import UNKNOWN, SignatureLibrary, score
from zvezda.autopsy.ranking import NaiveBayesRanker, Ranking, combine
from zvezda.calib import calibrate, evaluate
from zvezda.calib.data import RunData
from zvezda.fusion import FusionStage, OccupancyGrid2D
from zvezda.fusion.models import RadarFrame, RadarTarget, SonarReading
from zvezda.hw.ground import LAB_YAML
from zvezda.messages import (
    Envelope,
    Event,
    LoadCommand,
    Mode,
    PowerReading,
    Severity,
    SourceKind,
    ThermalReading,
)
from zvezda.sim import Plant
from zvezda.sim.plant import REPO_ROOT, SPACECRAFT_YAML
from zvezda.sim.scene import default_prox_ops_scene
from zvezda.sim.sensors import (
    Lidar2DSim,
    RadarLD2450Sim,
    ThermalCameraMLX90640Sim,
    UltrasonicArraySim,
)
from zvezda.tvac import NodeStatus, TvacController, TvacProfile
from zvezda.tvac.runner import ApiLink, run_api
from zvezda.twin import LabEnvironment, PowerModel, ThermalNetwork, TwinStage
from zvezda.twin.environment import K0

LEO = REPO_ROOT / "config" / "tvac" / "leo_default.yaml"


# --------------------------------------------------------------------------- C1: TwinStage
def test_c1_twin_stage_guards_nonfinite_oor_and_zero_sigma() -> None:
    stage = TwinStage.from_yaml(
        SPACECRAFT_YAML,
        ensemble=0,
        sensor_sigma_c=0.0,
        power_sigma_w=0.0,
        model_sigma_floor_c=0.0,
        assim_gain_per_s=0.1,
    )
    node = stage.net.node_ids[0]
    grp = next(iter(stage.power.groups))
    base_load = stage.loads[grp]

    # Seed t_us = 0 with a valid reading.
    out0 = stage.process(
        Envelope(f"sim.probe.{node}", SourceKind.SIM, 0, 0, ThermalReading(node=node, temp_c=20.0))
    )
    assert len(out0) == 1
    assert out0[0].payload.sigma == 0.0
    assert out0[0].payload.whitened == 0.0

    # Advance to t = 1s with a valid load command so subsequent bad readings at t = 1s do not step _X.
    stage.process(Envelope("onboard.supervisor", SourceKind.SIM, 1, 1_000_000, LoadCommand(grp, base_load)))
    x_at_1s = stage._X.copy()
    # Non-finite and <= -K0 thermal readings are ignored before touching state or init_vals.
    for bad_t in (math.nan, math.inf, -math.inf, -K0, -300.0):
        out = stage.process(
            Envelope(
                f"sim.probe.{node}", SourceKind.SIM, 1, 1_000_000, ThermalReading(node=node, temp_c=bad_t)
            )
        )
        assert not any(getattr(e.payload, "TYPE", None) == "residual" for e in out)
    assert np.array_equal(stage._X, x_at_1s)

    # Fresh stage: bad reading must not populate _init_vals or _seen.
    fresh = TwinStage.from_yaml(SPACECRAFT_YAML, ensemble=0)
    assert fresh.process(
        Envelope(f"sim.probe.{node}", SourceKind.SIM, 0, 0, ThermalReading(node=node, temp_c=math.nan))
    ) == []
    assert fresh._init_vals == {}
    assert fresh._seen == set()
    assert fresh._last_meas_us == {}

    # Non-finite LoadCommand and PowerReading are ignored; zero power_sigma_w yields whitened=0.0.
    for bad_w in (math.nan, math.inf, -math.inf):
        stage.process(Envelope("onboard.supervisor", SourceKind.SIM, 2, 1_000_000, LoadCommand(grp, bad_w)))
        assert stage.loads[grp] == base_load
        out_p = stage.process(
            Envelope(f"sim.power.{grp}", SourceKind.SIM, 3, 1_000_000, PowerReading(grp, 5.0, 0.1, bad_w))
        )
        assert not any(getattr(e.payload, "TYPE", None) == "residual" for e in out_p)

    out_pz = stage.process(
        Envelope(f"sim.power.{grp}", SourceKind.SIM, 4, 1_000_000, PowerReading(grp, 5.0, 0.1, base_load))
    )
    res_p = [e.payload for e in out_pz if getattr(e.payload, "TYPE", None) == "residual"][-1]
    assert res_p.sigma == 0.0
    assert res_p.whitened == 0.0

    # Out-of-order thermal reading must not apply negative assimilation gain or rewind _last_meas_us.
    stage.process(
        Envelope(f"sim.probe.{node}", SourceKind.SIM, 5, 10_000_000, ThermalReading(node=node, temp_c=20.0))
    )
    x_before = stage._X.copy()
    last_before = stage._last_meas_us[node]
    stage.process(
        Envelope(f"sim.probe.{node}", SourceKind.SIM, 6, 5_000_000, ThermalReading(node=node, temp_c=80.0))
    )
    assert np.array_equal(stage._X, x_before)
    assert stage._last_meas_us[node] == last_before


# --------------------------------------------------------------------------- C2: Whitener / PeriodicBaseline
def test_c2_whitener_quantized_set_model_and_periodic_baseline(monkeypatch: pytest.MonkeyPatch) -> None:
    # Majority-constant quantized DS18B20 LSB series: MAD(eo) == 0, std(eo) > 0.
    x = np.full(100, 20.0)
    x[::5] = 20.0625
    mu, phi, sigma = Whitener.fit(x)
    assert math.isfinite(mu) and math.isfinite(phi) and sigma > 1e-3

    # Force pass-1 / pass-2 empty mask handling cleanly via degenerate input check.
    # Also test pass-2 fallback directly by making ok all-False when median is outside 5*se is impossible
    # for standard arrays, so verify with a monkeypatched _robust_scale edge value.
    import zvezda.anomaly.whitening as whit_mod

    orig_scale = whit_mod._robust_scale
    monkeypatch.setattr(whit_mod, "_robust_scale", lambda arr: 1e-12)
    arr = np.linspace(0.0, 10.0, 20)
    mu_e, phi_e, sig_e = Whitener.fit(arr)
    assert math.isfinite(mu_e) and phi_e == 0.0 and sig_e > 0.0
    monkeypatch.setattr(whit_mod, "_robust_scale", orig_scale)

    # adapt_alpha validation
    with pytest.raises(ValueError):
        Whitener(adapt_alpha=-0.01)
    with pytest.raises(ValueError):
        Whitener(adapt_alpha=1.5)

    # set_model clamps phi and rejects non-finite params; non-finite prev becomes None.
    w = Whitener(warmup=10)
    w.set_model(1.0, 2.5, 0.5, prev=math.nan)
    assert w.phi == 0.99 and w._prev is None
    w.set_model(1.0, -3.0, 0.5, prev=1.0)
    assert w.phi == -0.99 and w._prev == 1.0
    for bad in ((math.nan, 0.0, 1.0), (0.0, math.inf, 1.0), (0.0, 0.0, math.nan)):
        with pytest.raises(ValueError):
            w.set_model(*bad)

    # update() skips non-finite values without changing state.
    assert w.update(math.nan) is None
    assert w.update(math.inf) is None
    assert w._prev == 1.0

    # PeriodicBaseline: drift() safe before fit(), and fit() filters non-finite samples.
    pb = PeriodicBaseline(period_s=100.0, harmonics=2, drift_order=1)
    assert np.array_equal(pb.drift(np.array([-10.0, 0.0])), np.zeros(2))
    t = np.linspace(0.0, 100.0, 60)
    y = np.sin(2.0 * math.pi * t / 100.0)
    t_dirty = np.append(t, [math.nan, 50.0])
    y_dirty = np.append(y, [1.0, math.inf])
    pb.fit(t_dirty, y_dirty)
    assert pb.ready and math.isfinite(pb(25.0))


# --------------------------------------------------------------------------- C3: metrics / detectors
def test_c3_detectors_and_metrics_guards() -> None:
    c = Cusum(k=0.5, h=4.0)
    assert c.update(math.nan, 100) == []
    assert c.update(math.inf, 200) == []
    assert c.s_pos == 0.0 and c.s_neg == 0.0

    e = Ewma(lam=0.2, L=3.0)
    assert e.update(math.nan, 100) == []
    assert e.update(-math.inf, 200) == []
    assert e.w == 0.0 and e.n == 0

    z = np.array([0.0, math.nan, math.inf, 6.0, 0.0])
    alarms = _cusum_alarm_idx(z, 0.5, np.array([4.0]))
    assert alarms == [[3]]

    with pytest.raises(ValueError):
        _whiten(np.zeros(10), warmup=10)
    with pytest.raises(ValueError):
        _whiten(np.zeros(10), warmup=0)

    for bad_n, bad_conf in ((-1, 0.95), (0, 0.0), (0, 1.0), (0, 1.2)):
        with pytest.raises(ValueError):
            poisson_upper(bad_n, bad_conf)


# --------------------------------------------------------------------------- C4: TVAC runner / controller
def test_c4_tvac_runner_retries_zero_and_resume_rejects_stale_hk() -> None:
    p = TvacProfile.from_yaml(LEO)
    p = TvacProfile.from_dict({**p.cfg, "start_delay_s": 0.0, "duration_s": 20.0})

    # Scenario 1: controller's ABORTED 0 W command raises OSError -> finally MUST retry.
    calls: list[float] = []
    health = {"mode": "NOMINAL", "arm_switch": True, "running": True}
    clock = {"t": 0.0}

    def post_fail_once(path, body):
        if body["step"] == "arm":
            pw = float(body["args"]["power_w"])
            calls.append(pw)
            if pw == 0.0 and calls.count(0.0) == 1:
                raise OSError("transient disconnect")
            return {"tc_id": len(calls), "stage": "ARMED", "reports": [{"stage": "ARMED"}]}
        return {"tc_id": body["args"]["tc_id"], "stage": "STARTED",
                "reports": [{"stage": "ACCEPTED"}, {"stage": "STARTED"}]}

    def sleep(dt):
        clock["t"] += dt
        health["mode"] = "SAFE"

    res = run_api(p, ApiLink(get=lambda _: dict(health), post=post_fail_once),
                  clock=lambda: clock["t"], sleep=sleep, poll_s=1.0)
    assert res.state == "ABORTED"
    assert calls.count(0.0) == 2

    # Scenario 2: controller's ABORTED 0 W command is REJECTED -> finally MUST retry.
    calls2: list[float] = []
    health2 = {"mode": "NOMINAL", "arm_switch": True, "running": True}
    clock2 = {"t": 0.0}

    def post_reject_once(path, body):
        if body["step"] == "arm":
            pw = float(body["args"]["power_w"])
            calls2.append(pw)
            if pw == 0.0 and calls2.count(0.0) == 1:
                return {"tc_id": len(calls2), "stage": "REJECTED", "reports": [{"stage": "REJECTED"}]}
            return {"tc_id": len(calls2), "stage": "ARMED", "reports": [{"stage": "ARMED"}]}
        return {"tc_id": body["args"]["tc_id"], "stage": "STARTED",
                "reports": [{"stage": "ACCEPTED"}, {"stage": "STARTED"}]}

    def sleep2(dt):
        clock2["t"] += dt
        health2["mode"] = "SAFE"

    run_api(p, ApiLink(get=lambda _: dict(health2), post=post_reject_once),
            clock=lambda: clock2["t"], sleep=sleep2, poll_s=1.0)
    assert calls2.count(0.0) == 2

    # Scenario 3: confirmed 0 W command does NOT duplicate in finally.
    calls3: list[float] = []
    health3 = {"mode": "NOMINAL", "arm_switch": True, "running": True}
    clock3 = {"t": 0.0}

    def post_ok(path, body):
        if body["step"] == "arm":
            calls3.append(float(body["args"]["power_w"]))
            return {"tc_id": len(calls3), "stage": "ARMED", "reports": [{"stage": "ARMED"}]}
        return {"tc_id": body["args"]["tc_id"], "stage": "STARTED",
                "reports": [{"stage": "ACCEPTED"}, {"stage": "STARTED"}]}

    def sleep3(dt):
        clock3["t"] += dt
        health3["mode"] = "SAFE"

    run_api(p, ApiLink(get=lambda _: dict(health3), post=post_ok),
            clock=lambda: clock3["t"], sleep=sleep3, poll_s=1.0)
    assert calls3.count(0.0) == 1

    # TvacController.resume() rejects stale and NaN hk_age_s.
    ctl = TvacController(p)
    ctl.update(0.0, NodeStatus())
    ctl.update(1.0, NodeStatus(arm_switch=False))
    assert ctl.state == "HOLD"
    assert not ctl.resume(2.0, NodeStatus(hk_age_s=p.stale_hk_s + 1.0))
    assert not ctl.resume(2.0, NodeStatus(hk_age_s=math.nan))
    assert ctl.resume(2.0, NodeStatus(hk_age_s=0.1))


# --------------------------------------------------------------------------- M4: network / environment
def test_m4_network_and_lab_environment_guards() -> None:
    net = ThermalNetwork.from_yaml(SPACECRAFT_YAML)
    env = net.environment
    assert env is not None

    with pytest.raises(ValueError):
        net.initial_state(-K0)
    with pytest.raises(ValueError):
        net.initial_state(math.nan)
    with pytest.raises(ValueError):
        net.initial_state({net.node_ids[0]: -300.0})

    prm = net.ensemble_params(2, np.random.default_rng(0))
    X = np.tile(net.initial_state(20.0), (2, 1))
    P = np.zeros(net.n)
    assert np.array_equal(net.step_batch(X, 0.0, P, env, 0.0, prm), X)
    assert np.array_equal(net.step_batch(X, -5.0, P, env, 0.0, prm), X)

    # Extreme power causing Newton non-finite overflow triggers sub-stepping and warns cleanly.
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        T_ext = net._solve_be(X, 1e6, np.full(net.n, 1e120), env, 1e6, prm, max_iter=3)
    assert np.all(np.isfinite(T_ext))
    assert any(issubclass(w.category, RuntimeWarning) for w in caught)

    # LabEnvironment cache invalidates on value changes and weakref safety.
    lab_net = ThermalNetwork.from_yaml(LAB_YAML)
    lab_env = LabEnvironment(t_room_c=22.0, h_w_m2k=7.0, mounts={"structure": 0.2})
    b1 = lab_env.boundary(lab_net, 0.0)
    lab_env.t_room_c = 30.0
    b2 = lab_env.boundary(lab_net, 0.0)
    assert not np.allclose(b1.t_lin_k, b2.t_lin_k)
    lab_net.area_m2[0] *= 2.0
    b3 = lab_env.boundary(lab_net, 0.0)
    assert not np.allclose(b2.g_w_k, b3.g_w_k)

    # Re-create network after GC so id() reuse cannot return stale boundary.
    temp_net = ThermalNetwork.from_yaml(LAB_YAML)
    _ = lab_env.boundary(temp_net, 0.0)
    del temp_net
    gc.collect()
    new_net = ThermalNetwork.from_yaml(LAB_YAML)
    new_net.area_m2[:] = 0.123
    b_new = lab_env.boundary(new_net, 0.0)
    assert np.allclose(b_new.g_w_k[1:], 7.0 * 0.123)


# --------------------------------------------------------------------------- M6: fusion stage / grid
def test_m6_fusion_rate_alarm_blocks_recovery_and_sonar_dedup_radar_finite() -> None:
    stage = FusionStage(seed=42, stuck_n=3, re_enable_n=3, max_rate_mps=5.0, ghost_prob=0.0)
    # Force channel 1 into isolated state.
    for i in range(4):
        stage._check_sonar_l0_and_fdir(
            SonarReading(
                t_aligned_us=(i + 1) * 180_000,
                channel=1,
                mount_angle_rad=0.0,
                fov_rad=math.radians(30.0),
                range_m=0.50,
                raw_echo_us=2915,
                valid=True,
            )
        )
    assert stage.mode is Mode.DEGRADED
    assert stage.isolated_channels == ["sonar.1"]

    # Feed rapidly jumping valid in-range readings that trigger PLAUS_RATE: must NOT recover.
    for k, rng_m in enumerate((2.50, 0.40, 2.60, 0.35), start=5):
        stage._check_sonar_l0_and_fdir(
            SonarReading(
                t_aligned_us=k * 180_000,
                channel=1,
                mount_angle_rad=0.0,
                fov_rad=math.radians(30.0),
                range_m=rng_m,
                raw_echo_us=round(rng_m * 5830),
                valid=True,
            )
        )
    assert stage.mode is Mode.DEGRADED
    assert stage._recovery_good[1] == 0

    # Sonar free-cell deduplication: near-field cell shared by all 7 rays gets -0.26 once.
    grid = OccupancyGrid2D(size=48, extent_m=2.0, sonar_min_range_m=0.22)
    grid.update_sonar(
        SonarReading(
            t_aligned_us=60_000,
            channel=1,
            mount_angle_rad=0.0,
            fov_rad=math.radians(30.0),
            range_m=1.0,
            raw_echo_us=5830,
            valid=True,
        )
    )
    r, c, _ = grid._xy_to_rc(0.26, 0.0)
    assert grid._sonar_ch_l[1][int(r), int(c)] == pytest.approx(-0.26)
    rh, ch_, _ = grid._xy_to_rc(1.0, 0.0)
    assert grid._sonar_ch_l[1][int(rh), int(ch_)] == pytest.approx(0.68)

    # Radar ignores non-finite targets cleanly.
    grid.update_radar(
        RadarFrame(
            t_aligned_us=100_000,
            targets=(
                RadarTarget(target_id=0, x_m=math.nan, y_m=0.5, speed_mps=0.0),
                RadarTarget(target_id=1, x_m=0.5, y_m=math.inf, speed_mps=0.0),
            ),
            max_range_m=6.0,
            fov_rad=math.radians(120.0),
        )
    )
    assert np.all(np.isfinite(grid._radar_l)) and np.all(grid._radar_l == 0.0)


# --------------------------------------------------------------------------- M8: calib/fit.py
def test_m8_calib_noiseless_nonconverged_and_per_run_steady_mask() -> None:
    with open(LAB_YAML, encoding="utf-8") as f:
        base_cfg = yaml.safe_load(f)
    net = ThermalNetwork.from_dict(base_cfg)
    power = PowerModel.from_dict(base_cfg)
    dt = 2.0
    n_steps = 100
    groups = list(power.groups)
    loads = power.nominal_loads()
    x = net.initial_state(22.0)
    meas = np.empty((n_steps, net.n))
    L = np.tile([loads[g] for g in groups], (n_steps, 1))
    for k in range(n_steps):
        if k:
            x = net.step(x, dt, power.node_heat_w(loads), None, (k - 1) * dt)
        meas[k] = x - K0
    run = RunData(
        t_s=np.arange(n_steps) * dt,
        meas_c=meas,
        loads=L,
        room_c=np.full(n_steps, 22.0),
        node_ids=list(net.node_ids),
        groups=groups,
        dt_s=dt,
    )

    # Noiseless fit (s2 near 0) still produces finite sigma and corr.
    res = calibrate(base_cfg, [run], sigma_y_c=0.1, fit={"bias": False, "C": False, "G": False, "R": False})
    assert np.all(np.isfinite(res.sigma))
    assert np.all(np.isfinite(res.corr))

    # Non-converged fit appends sol.message to warnings.
    res_nc = calibrate(base_cfg, [run], max_nfev=1)
    assert any("optimiser did not converge" in w for w in res_nc.warnings)

    # Multi-run steady_mask is computed per run (no boundary jump contamination).
    r1 = RunData(
        t_s=np.arange(100) * 2.0,
        meas_c=np.full((100, net.n), 22.0),
        loads=L,
        room_c=np.full(100, 22.0),
        node_ids=list(net.node_ids),
        groups=groups,
        dt_s=2.0,
    )
    r2 = RunData(
        t_s=np.arange(100) * 2.0,
        meas_c=np.full((100, net.n), 50.0),
        loads=L,
        room_c=np.full(100, 50.0),
        node_ids=list(net.node_ids),
        groups=groups,
        dt_s=2.0,
    )
    ev = evaluate(base_cfg, base_cfg, [r1, r2])
    # Each 100-sample run at dt=2s has window w=61 (half=30), so 40 steady samples per run = 80 total.
    assert ev["before"]["per_node"][net.node_ids[0]]["n_steady"] == 80


# --------------------------------------------------------------------------- Quick wins
def test_quick_wins_plausibility_sim_and_autopsy() -> None:
    # RateCheck ignores t_us <= prev[0] without overwriting _prev.
    rc = RateCheck(max_rate_per_s=5.0)
    assert rc.check(1_000_000, 20.0) == []
    assert rc.check(500_000, 99.0) == []
    assert rc._prev == (1_000_000, 20.0)
    assert rc.check(1_000_000, 99.0) == []
    assert rc._prev == (1_000_000, 20.0)

    # Plant: abs(v) < 1e-6 guard and heatsink_degraded magnitude > 0 validation.
    plant = Plant(seed=1)
    for g in plant.groups:
        plant.rails_v[g] = 0.0
    plant.pw_cfg["voltage_sigma_v"] = 0.0
    envs = plant._power_readings(0)
    assert all(e.payload.current_a == 0.0 for e in envs)
    with pytest.raises(ValueError):
        plant.on_event(
            0,
            Event(
                "FAULT_INJECTED",
                Severity.INFO,
                "fdir",
                "",
                "bad",
                "",
                {"fault": "heatsink_degraded", "target": "fpga", "magnitude": 0.0},
            ),
        )
    with pytest.raises(ValueError):
        plant.on_event(
            0,
            Event(
                "FAULT_INJECTED",
                Severity.INFO,
                "fdir",
                "",
                "bad",
                "",
                {"fault": "heatsink_degraded", "target": "fpga", "magnitude": -2.0},
            ),
        )

    # sensors.py: sub-absolute-zero clamping and positive parameter checks.
    t_app = ThermalCameraMLX90640Sim.apparent_temp_c(-300.0, 0.95, 22.0, 0.95)
    t_zero = ThermalCameraMLX90640Sim.apparent_temp_c(-273.15, 0.95, 22.0, 0.95)
    assert t_app == pytest.approx(t_zero)
    scene = default_prox_ops_scene()
    with pytest.raises(ValueError):
        UltrasonicArraySim(scene, slot_period_us=0)
    with pytest.raises(ValueError):
        Lidar2DSim(scene, num_beams=0)
    with pytest.raises(ValueError):
        RadarLD2450Sim(scene, update_hz=0.0)

    # autopsy/scoring.py: clip p to [0, 1] and canonicalize pred before indexing confusion.
    reps = [
        {"hypotheses": [{"fault": "eclipse_exit_shock", "prob": 1.5}, {"fault": UNKNOWN, "prob": -0.2}]},
        {"hypotheses": [{"fault": "not_a_real_fault", "prob": math.nan}]},
    ]
    s = score(reps, ["environment", "harness_short"])
    assert s["confusion"]["environment"]["environment"] == 1
    assert s["confusion"][UNKNOWN][UNKNOWN] == 1
    assert math.isfinite(s["brier"]) and math.isfinite(s["ece"])

    # autopsy/ranking.py: zero prior guard and combine tot > 0 guard.
    lib = SignatureLibrary.load()
    ranker = NaiveBayesRanker(lib)
    zero_key = next(iter(ranker.priors))
    ranker.priors[zero_key] = 0.0
    fv = {name: next(iter(spec.values)) for name, spec in lib.features.items()}
    r = ranker.rank(fv)
    assert all(math.isfinite(v) for v in r.posterior.values())

    with pytest.raises(ValueError):
        combine([Ranking(posterior={"a": 0.5, "b": 0.5}, log_lr={"a": 0.0, "b": 0.0})], weights=[0.0])
    assert combine([Ranking(posterior={"a": 0.0, "b": 0.0}, log_lr={"a": 0.0, "b": 0.0})]) == {
        "a": 0.5,
        "b": 0.5,
    }
