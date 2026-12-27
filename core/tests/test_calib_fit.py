"""Calibration: forward model vs ThermalNetwork, parameter recovery, hold-out, identifiability, excitation."""
import copy
import itertools

import numpy as np
import pytest
import yaml

from zvezda.calib import (
    LabModel,
    RunData,
    calibrate,
    design_excitation,
    extract_run,
    simulate_network,
    steady_mask,
    tracking_metrics,
)
from zvezda.calib.excitation import TimedTc, simulate_profile
from zvezda.hw.ground import LAB_YAML
from zvezda.messages import Envelope, Housekeeping, LoadCommand, SourceKind, ThermalReading
from zvezda.twin import PowerModel, ThermalNetwork


@pytest.fixture(scope="module")
def base_cfg():
    with open(LAB_YAML, encoding="utf-8") as f:
        return yaml.safe_load(f)


def lab():
    return ThermalNetwork.from_yaml(LAB_YAML), PowerModel.from_yaml(LAB_YAML)


def synthetic_run(cfg, duration_s, tcs, *, noise=0.05, bias=None, seed=0, dt=2.0):
    """Probe readings from ThermalNetwork(cfg) driven by timed SET_LOADs, starting at room temperature."""
    net, power = ThermalNetwork.from_dict(cfg), PowerModel.from_dict(cfg)
    rng = np.random.default_rng(seed)
    n_steps = int(duration_s / dt) + 1
    loads = power.nominal_loads()
    groups = list(power.groups)
    x = net.initial_state(cfg["environment"]["t_room_c"])
    meas = np.empty((n_steps, net.n))
    L = np.empty((n_steps, len(groups)))
    pend = sorted(tcs, key=lambda t: t.t_s)
    b = np.array([(bias or {}).get(n, 0.0) for n in net.node_ids])
    for k in range(n_steps):
        t = k * dt
        while pend and pend[0].t_s <= t - dt / 2:
            tc = pend.pop(0)
            loads[tc.args["group"]] = tc.args["power_w"]
        if k:
            x = net.step(x, dt, power.node_heat_w(loads), None, t - dt)
        L[k] = [loads[g] for g in groups]
        meas[k] = x - 273.15 + b + noise * rng.standard_normal(net.n)
    return RunData(t_s=np.arange(n_steps) * dt, meas_c=meas, loads=L,
                   room_c=np.full(n_steps, cfg["environment"]["t_room_c"]), node_ids=list(net.node_ids),
                   groups=groups, dt_s=dt)


def perturbed(cfg, seed=3, c=0.08, g=0.12, a=0.12):
    rng = np.random.default_rng(seed)
    out = copy.deepcopy(cfg)
    for nd in out["nodes"]:
        nd["C_j_per_k"] *= float(np.exp(c * rng.standard_normal()))
        nd["surface"]["area_m2"] *= float(np.exp(a * rng.standard_normal()))
    for lk in out["links"]:
        lk["G_w_per_k"] *= float(np.exp(g * rng.standard_normal()))
    out["environment"]["mounts"]["structure"] *= 1.3
    return out


def test_fast_model_matches_thermal_network(base_cfg):
    net, power = lab()
    tcs = [TimedTc(60.0, "SET_LOAD", {"group": "heater_1", "power_w": 5.0}),
           TimedTc(500.0, "SET_LOAD", {"group": "payload", "power_w": 0.0}),
           TimedTc(900.0, "SET_LOAD", {"group": "heater_1", "power_w": 1.0})]
    run = synthetic_run(base_cfg, 1400, tcs, noise=0.0, dt=1.0)
    m = LabModel(net)
    fast = m.simulate(np.zeros((1, m.p)), run, run.heat_w(power, net), init="room")[0]
    ref = simulate_network(net, power, run, T0_c=np.full(net.n, 22.0))
    assert np.abs(fast - ref).max() < 5e-3


def test_fit_recovers_known_parameters_within_uncertainty(base_cfg):
    net, power = lab()
    truth = perturbed(base_cfg)
    prof = design_excitation(net, power, {"n_steps": 6, "secondary": {"payload": [0.0, 1.5], "bus_5v": [1.0, 2.0]},
                                          "cooldown_s": 300})
    bias = {"panel_pz": 0.2, "fpga": -0.15}
    run = synthetic_run(truth, prof.duration_s, prof.telecommands, bias=bias, seed=1)
    hold = synthetic_run(truth, 1800, [TimedTc(30, "SET_LOAD", {"group": "heater_1", "power_w": 3.0}),
                                       TimedTc(900, "SET_LOAD", {"group": "heater_1", "power_w": 0.5})],
                         bias=bias, seed=2)
    res = calibrate(base_cfg, [run], [hold], sigma_y_c=0.05)
    assert res.stats["init"] == ["room"]
    tnet = ThermalNetwork.from_dict(truth)
    z = []
    for j, p in enumerate(res.model.params):
        fam, _, key = p.name.partition(":")
        if fam == "C":
            true = np.log(tnet.node(key).C_j_per_k / p.base)
        elif fam == "A":
            true = np.log(tnet.node(key).area_m2 / p.base)
        elif fam == "G":
            a, b = key.split("-")
            true = np.log(next(lk.g_w_per_k for lk in tnet.links if (lk.a, lk.b) == (a, b)) / p.base)
        elif fam == "M":
            true = np.log(1.3)
        elif fam == "bias":
            true = bias.get(key, 0.0)
        else:
            true = 0.0
        z.append((res.theta[j] - true) / res.sigma[j])
    z = np.abs(np.array(z))
    assert np.all(z < 4.0) and np.mean(z < 2.0) > 0.85, sorted(zip(z.round(2), res.model.names))[-5:]
    # the heated plate and the probe bias are pinned tightly
    assert res.value("C:panel_pz") == pytest.approx(tnet.node("panel_pz").C_j_per_k, rel=0.03)
    assert res.value("bias:panel_pz") == pytest.approx(0.2, abs=0.03)
    # hold-out validation: much better than the uncalibrated model, at noise level once biases are removed
    before, after = res.holdout["before"]["summary"], res.holdout["after_bias_corrected"]["summary"]
    assert after["rmse_max"] < 0.08 < before["rmse_max"]
    assert all(v < 0.08 for v in res.fit_rmse_c.values())


def test_identifiability_warnings_for_unexcited_parameters(base_cfg):
    # heater never used: the heated plate's C cannot be identified (prior-dominated) -> warning
    run = synthetic_run(base_cfg, 1200, [], seed=4)
    res = calibrate(base_cfg, [run], fit={"bias": False, "M": False, "R": False}, max_nfev=10)
    assert any(w.startswith("C:panel_pz: poorly constrained") for w in res.warnings)
    j = res.model.names.index("C:panel_pz")
    assert res.sigma[j] > 0.5 * res.model.params[j].prior_sigma


def test_extract_run_resamples_and_follows_applied_loads():
    net, power = lab()
    envs = []
    for k in range(1, 21):
        t = 1_000_000 + k * 1_000_000
        for nid in net.node_ids:
            envs.append(Envelope(f"hw.probe.{nid}", SourceKind.HW, k, t, ThermalReading(nid, 22.0 + 0.1 * k)))
    envs.append(Envelope("onboard.supervisor", SourceKind.HW, 0, 5_000_000, LoadCommand("payload", 0.5)))
    envs.append(Envelope("ground.tc", SourceKind.GROUND, 0, 6_000_000, LoadCommand("payload", 9.0)))   # not applied
    envs.append(Envelope("hw.node1", SourceKind.HW, 0, 10_000_000, Housekeeping({"heater_w": 2.0})))
    envs.append(Envelope("hw.probe.room", SourceKind.HW, 0, 2_000_000, ThermalReading("room", 23.0)))
    run = extract_run(sorted(envs, key=lambda e: e.t_aligned_us), net, power, dt_s=1.0)
    gi = run.groups.index
    assert run.n_steps == 20 and run.meas_c[0, 0] == pytest.approx(22.1)
    assert run.loads[0, gi("payload")] == 1.5 and run.loads[5, gi("payload")] == 0.5
    assert run.loads[7, gi("heater_1")] == 0.0 and run.loads[9, gi("heater_1")] == 2.0
    assert np.all(run.room_c == 23.0)
    sl = run.slice(5.0, 10.0)
    assert sl.n_steps == 6 and sl.t_s[0] == 0.0 and sl.meas_c[0, 0] == pytest.approx(22.6)


def test_excitation_respects_limits_dwell_and_heater_max():
    net, power = lab()
    prof = design_excitation(net, power, {"secondary": {"payload": [0.0, 1.5]}})
    heater = [t for t in prof.telecommands if t.args["group"] == "heater_1"]
    assert all(t.command == "SET_LOAD" for t in prof.telecommands)
    assert all(0.0 <= t.args["power_w"] <= 5.0 for t in heater)
    assert heater[-1].args["power_w"] == 0.0 and heater[0].t_s >= 120.0
    gaps = np.diff([t.t_s for t in heater])
    assert np.all(gaps >= 3.0 * prof.tau_heated_s - 1e-6) and prof.dwell_s >= 300
    levels = [t.args["power_w"] for t in heater]
    assert all(a != b for a, b in itertools.pairwise(levels)) and max(levels) == pytest.approx(prof.heater_safe_max_w)
    for nd in net.nodes:
        assert prof.predicted_max_c[nd.id] <= nd.limit_c - 15.0
    # a heater stronger than the limits allow is capped by the predicted steady state (+ margin)
    big = design_excitation(net, power, {"heater_max_w": 100.0})
    assert 10.0 < big.heater_safe_max_w < 100.0
    pred = simulate_profile(net, power, big.telecommands, big.duration_s)
    assert max(pred[nd.id] - (nd.limit_c - 15.0) for nd in net.nodes) <= 0.0
    with pytest.raises(ValueError):
        design_excitation(net, power, {"limit_margin_c": 80.0})


def test_steady_state_mask_and_tracking_metrics():
    t = np.arange(0, 1200.0)
    y = np.where(t < 600, 22 + 10 * (1 - np.exp(-t / 60)), 32.0)[:, None]
    ss = steady_mask(y, 1.0)
    assert not ss[100, 0] and ss[900, 0]
    m = tracking_metrics(y, y - 0.5, ["x"], 1.0)
    assert m["x"]["rmse"] == pytest.approx(0.5) and m["x"]["steady_max"] == pytest.approx(0.5)
