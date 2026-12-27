"""Thermal network: analytical RC, energy balance, stiffness, eclipse, forecast, determinism."""
from __future__ import annotations

import itertools
import math
from pathlib import Path

import numpy as np
import pytest

from zvezda.twin import LabEnvironment, OrbitEnvironment, PowerModel, ThermalNetwork
from zvezda.twin.environment import K0

CFG = Path(__file__).resolve().parents[2] / "config" / "thermal"
SC = CFG / "spacecraft.yaml"
LAB = CFG / "lab_rig.yaml"


def one_node(C: float = 100.0, g_mount: float = 0.5) -> tuple[ThermalNetwork, LabEnvironment]:
    net = ThermalNetwork.from_dict({"nodes": [{"id": "a", "C_j_per_k": C}]})
    env = LabEnvironment(t_room_c=20.0, h_w_m2k=0.0, mounts={"a": g_mount}, radiation=False)
    return net, env


def test_one_node_rc_matches_exponential() -> None:
    C, G, P = 100.0, 0.5, 2.0          # tau = 200 s, dT_inf = 4 K
    net, env = one_node(C, G)
    x = net.initial_state(20.0)
    dt, t = 0.1, 0.0
    max_rel = 0.0
    for _ in range(6000):            # 600 s = 3 tau
        x = net.step(x, dt, {"a": P}, env, t)
        t += dt
        rise = net.temps_c(x)["a"] - 20.0
        exact = P / G * (1.0 - math.exp(-t / (C / G)))
        if t > 1.0:
            max_rel = max(max_rel, abs(rise - exact) / exact)
    assert max_rel < 0.01


def test_steady_state_energy_balance_lab() -> None:
    net = ThermalNetwork.from_yaml(LAB)
    power = PowerModel.from_yaml(LAB)
    heat = power.node_heat_w(power.nominal_loads())
    x = net.steady_state(heat)
    q_in = sum(heat.values())
    q_out = net.environment_loss_w(x, None, 0.0)
    assert q_out == pytest.approx(q_in, rel=1e-6)
    assert np.max(np.abs(net.net_heat_w(x, heat, None, 0.0))) < 1e-6
    # every powered node is warmer than the room
    temps = net.temps_c(x)
    assert all(temps[n] > 22.0 for n in heat)


def test_steady_state_energy_balance_orbit_frozen_sun() -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    env = net.environment
    heat = power.node_heat_w(power.nominal_loads())
    x = net.steady_state(heat, env, t_s=0.0)
    absorbed = sum(env.external_heat_w(net, 0.0).values())
    assert net.environment_loss_w(x, env, 0.0) == pytest.approx(sum(heat.values()) + absorbed, rel=1e-6)


@pytest.mark.parametrize("dt", [1.0, 10.0, 100.0, 600.0])
def test_stable_at_large_dt(dt: float) -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    env = net.environment
    loads = power.nominal_loads()
    loads["bus_5v"] = 6.0
    heat = power.node_heat_w(loads)
    x = net.initial_state(20.0)
    t = 0.0
    traj = []
    while t < 3 * 5400.0:
        x = net.step(x, dt, heat, env, t)
        t += dt
        traj.append(x.copy())
    a = np.array(traj) - K0
    assert np.all(np.isfinite(a))
    assert a.min() > -150.0 and a.max() < 150.0
    # regulator (tiny C) stays close to its quasi-static neighbourhood, no oscillation blow-up
    ir = net.index("regulator")
    assert np.max(np.abs(np.diff(a[:, ir]))) < 30.0


def test_large_dt_agrees_with_small_dt() -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    env = net.environment
    heat = power.node_heat_w(power.nominal_loads())
    xs = net.initial_state(20.0)
    xl = xs.copy()
    for k in range(6000):
        xs = net.step(xs, 0.1, heat, env, k * 0.1)
    for k in range(60):
        xl = net.step(xl, 10.0, heat, env, k * 10.0)
    assert np.max(np.abs(xs - xl)) < 1.0


def test_eclipse_cools_panels() -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    env = net.environment
    assert isinstance(env, OrbitEnvironment)
    heat = power.node_heat_w(power.nominal_loads())
    x = net.initial_state(20.0)
    t, dt = 0.0, 10.0
    while t < 2 * env.period_s:          # spin up two orbits
        x = net.step(x, dt, heat, env, t)
        t += dt
    # go to the start of eclipse
    while not env.in_eclipse(t):
        x = net.step(x, dt, heat, env, t)
        t += dt
    start = net.temps_c(x)["panel_pz"]
    while env.in_eclipse(t):
        x = net.step(x, dt, heat, env, t)
        t += dt
    end = net.temps_c(x)["panel_pz"]
    assert end < start - 20.0
    # sun returns: the panel warms again
    for _ in range(60):
        x = net.step(x, dt, heat, env, t)
        t += dt
    assert net.temps_c(x)["panel_pz"] > end + 5.0


def test_eclipse_fraction() -> None:
    env = OrbitEnvironment(period_s=5400.0, eclipse_fraction=0.35)
    ts = np.arange(0.0, 5400.0, 1.0)
    frac = np.mean([env.in_eclipse(t) for t in ts])
    assert frac == pytest.approx(0.35, abs=0.005)
    assert env.sun_fraction(0.0) == 1.0 and env.sun_fraction(2700.0) == 0.0


def test_forecast_band_contains_mean_and_widens() -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    env = net.environment
    loads = power.nominal_loads()
    loads["bus_5v"] = 5.0
    heat = power.node_heat_w(loads)
    x = net.initial_state(20.0)
    widths = []
    for h in (60.0, 300.0, 900.0):          # all in sunlight (eclipse starts at ~1755 s)
        fc = net.forecast(x, h, heat, env, 0.0, ensemble=32, seed=1)
        for mean, lo, hi in fc.values():
            assert lo <= mean <= hi
        widths.append(fc["fpga"][2] - fc["fpga"][1])
    assert all(b > a for a, b in itertools.pairwise(widths))
    assert widths[-1] > 0.5


def test_forecast_band_widens_lab() -> None:
    net = ThermalNetwork.from_yaml(LAB)
    power = PowerModel.from_yaml(LAB)
    loads = power.nominal_loads()
    loads["heater_1"] = 8.0
    heat = power.node_heat_w(loads)
    x = net.initial_state(22.0)
    widths = []
    for h in (60.0, 300.0, 900.0, 3600.0):
        fc = net.forecast(x, h, heat, None, 0.0, ensemble=32, seed=3)
        assert all(lo <= m <= hi for m, lo, hi in fc.values())
        widths.append(fc["panel_pz"][2] - fc["panel_pz"][1])
    assert all(b > a for a, b in itertools.pairwise(widths))


def test_forecast_deterministic() -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    heat = power.node_heat_w(power.nominal_loads())
    x = net.initial_state(15.0)
    a = net.forecast(x, 900.0, heat, None, 100.0, ensemble=16, seed=7)
    b = net.forecast(x, 900.0, heat, None, 100.0, ensemble=16, seed=7)
    c = net.forecast(x, 900.0, heat, None, 100.0, ensemble=16, seed=8)
    assert a == b
    assert a != c


def test_power_model_losses() -> None:
    power = PowerModel.from_yaml(SC)
    base = power.node_heat_w(power.nominal_loads())
    eta = power.regulator_efficiency
    assert base["regulator"] == pytest.approx(4.3 * (1 / eta - 1))
    assert base["fpga"] == pytest.approx(2.0 * 0.6 + 0.8 * 0.3)
    i = (4.3 / eta) / power.battery_voltage_v
    assert base["battery"] == pytest.approx(i * i * power.battery_r_int_ohm)
    more = power.node_heat_w(power.nominal_loads(), {"bus_5v": 1.0})
    assert more["fpga"] - base["fpga"] == pytest.approx(0.6)
    assert more["regulator"] > base["regulator"]
    direct = power.node_heat_w(power.nominal_loads(), {"node:radio": 0.5})
    assert direct["radio"] - base["radio"] == pytest.approx(0.5)


def test_model_dict_and_nodes() -> None:
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    ids = {n.id for n in net.nodes}
    for req in ("fpga", "regulator", "battery", "mcu", "radio", "panel_pz", "panel_nz", "structure", "radiator"):
        assert req in ids
    assert 10 <= len(net.nodes) <= 12
    assert set(power.groups) == {"bus_5v", "bus_3v3", "heater_1", "payload"}
    assert "bus_5v" in net.node("fpga").load_groups
    m = net.model_dict(power)
    assert {"nodes", "links", "load_groups"} <= set(m)
    assert all(len(nd["pos"]) == 3 and len(nd["size"]) == 3 for nd in m["nodes"])
    lab = ThermalNetwork.from_yaml(LAB)
    assert isinstance(lab.environment, LabEnvironment)


def test_orbit_performance_10min_10hz() -> None:
    import time
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    heat = power.node_heat_w(power.nominal_loads())
    x = net.initial_state(20.0)
    t0 = time.process_time()
    for k in range(6000):
        x = net.step(x, 0.1, heat, None, k * 0.1)
    assert time.process_time() - t0 < 5.0
