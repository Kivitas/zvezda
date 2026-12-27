"""SIM plant: truth model, sensors and fault effects."""
import numpy as np
import pytest

from zvezda.messages import Envelope, Event, LoadCommand, PowerReading, Severity, SourceKind, ThermalReading
from zvezda.sim import Plant
from zvezda.sim.plant import SPACECRAFT_YAML, STEP_US
from zvezda.twin import ThermalNetwork


def _inject(plant, t_us, fault, target="", magnitude=0.0):
    plant.on_event(t_us, Event("FAULT_INJECTED", Severity.INFO, "fdir", "", "x", "",
                               {"fault": fault, "target": target, "magnitude": magnitude}))


def _run(plant, t0_s, t1_s):
    out = []
    for k in range(round(t0_s * 10), round(t1_s * 10)):
        out += plant.step(k * STEP_US)
    return out


def _probe(envs, node, src="sim.probe."):
    return np.array([e.payload.temp_c for e in envs if isinstance(e.payload, ThermalReading)
                     and e.source_id == f"{src}{node}"])


def _power(envs, group):
    return np.array([e.payload.power_w for e in envs if isinstance(e.payload, PowerReading)
                     and e.payload.channel == group])


@pytest.fixture(scope="module")
def baseline():
    p = Plant(seed=3)
    return p, _run(p, 0, 120)


def test_rates_sources_and_contiguous_seq(baseline):
    p, envs = baseline
    by_src = {}
    for e in envs:
        by_src.setdefault(e.source_id, []).append(e)
    assert len(by_src["sim.probe.fpga"]) == 120                  # 1 Hz
    assert len(by_src["sim.power.bus_5v"]) == 240                # 2 Hz
    assert len(by_src["sim.ir_array"]) == 60 * len(p.ir_nodes)   # 0.5 Hz x nodes
    assert len(p.ir_nodes) >= 4
    for src, es in by_src.items():
        assert [e.seq for e in es] == list(range(len(es))), src
        assert all(e.kind is SourceKind.SIM for e in es)


def test_sensors_are_noisy_and_quantised(baseline):
    _, envs = baseline
    v = _probe(envs, "mcu")
    assert np.allclose(v / 0.0625, np.round(v / 0.0625))
    assert len(set(v.tolist())) > 3
    heater = _power(envs, "heater_1")                            # commanded 0 W, still noisy
    assert heater.std() > 0.003 and abs(heater.mean()) < 0.01


def test_truth_differs_from_twin_parameters_but_deterministic():
    nom = ThermalNetwork.from_yaml(SPACECRAFT_YAML)
    a, b = Plant(seed=1), Plant(seed=1)
    rel = np.abs(a.net.C / nom.C - 1)
    assert 0.001 < rel.mean() < 0.06
    assert np.array_equal(a.x, b.x)
    ea, eb = _run(a, 0, 5), _run(b, 0, 5)
    assert [e.to_dict() for e in ea] == [e.to_dict() for e in eb]
    assert not np.array_equal(Plant(seed=2).x, a.x)


def test_only_supervisor_load_commands_are_applied():
    p = Plant(seed=1)
    p.on_envelope(Envelope("ground.operator", SourceKind.GROUND, 0, 0, LoadCommand("payload", 0.0)))
    assert p.applied["payload"] == 1.5
    p.on_envelope(Envelope("onboard.supervisor", SourceKind.SIM, 0, 0, LoadCommand("payload", 0.0)))
    assert p.applied["payload"] == 0.0


def test_parasitic_load_raises_power_and_heats_bus_nodes_and_vanishes_when_off():
    p, q = Plant(seed=3), Plant(seed=3)
    _inject(q, 0, "parasitic_load", "bus_5v", 0.4)
    ep, eq = _run(p, 0, 300), _run(q, 0, 300)
    assert _power(eq, "bus_5v").mean() - _power(ep, "bus_5v").mean() == pytest.approx(0.4, abs=0.01)
    assert q.truth_c()["fpga"] - p.truth_c()["fpga"] > 0.3
    assert q.truth_c()["regulator"] - p.truth_c()["regulator"] > 0.3
    q.on_envelope(Envelope("onboard.supervisor", SourceKind.SIM, 0, 0, LoadCommand("bus_5v", 0.0)))
    assert q.parasitic_w() == {}
    assert abs(_power(_run(q, 300, 310), "bus_5v").mean()) < 0.01


def test_heatsink_degraded_heats_only_that_node_with_normal_power():
    p, q = Plant(seed=3), Plant(seed=3)
    _inject(q, 0, "heatsink_degraded", "fpga", 6.0)
    ep, eq = _run(p, 0, 600), _run(q, 0, 600)
    assert q.truth_c()["fpga"] - p.truth_c()["fpga"] > 5.0
    assert q.truth_c()["structure"] - p.truth_c()["structure"] < 0.0
    assert _power(eq, "bus_5v").mean() == pytest.approx(_power(ep, "bus_5v").mean(), abs=0.003)


def test_probe_drift_moves_probe_only():
    p = Plant(seed=3)
    _inject(p, 0, "probe_drift", "payload", 2.0)                 # degC per minute
    envs = _run(p, 0, 180)
    probe = _probe(envs, "payload")
    ir = np.array([e.payload.temp_c for e in envs if e.source_id == "sim.ir_array" and e.payload.node == "payload"])
    assert probe[-10:].mean() - probe[:10].mean() > 5.0
    assert abs(ir[-5:].mean() - ir[:5].mean()) < 1.5
    assert abs(p.truth_c()["payload"] - ir[-5:].mean()) < 1.5


def test_sensor_stuck_noise_burst_dropout():
    p = Plant(seed=3)
    _run(p, 0, 10)
    _inject(p, 10_000_000, "sensor_stuck", "mcu")
    _inject(p, 10_000_000, "sensor_noise_burst", "radio", 2.0)
    _inject(p, 10_000_000, "sensor_dropout", "regulator")
    envs = _run(p, 10, 70)
    assert len(set(_probe(envs, "mcu").tolist())) == 1
    assert np.diff(_probe(envs, "radio")).std() > 1.5
    assert len(_probe(envs, "regulator")) == 0
    p.on_event(70_000_000, Event("FAULT_CLEARED", Severity.INFO, "fdir", "", "", "", {"fault": "sensor_dropout"}))
    after = [e for e in _run(p, 70, 72) if e.source_id == "sim.probe.regulator"]
    assert after and after[0].seq == 70        # last one received was seq 9: the device kept counting -> gap


def test_battery_resistance_and_regulator_efficiency_faults_heat_their_nodes():
    p, b, r = Plant(seed=3), Plant(seed=3), Plant(seed=3)
    _inject(b, 0, "battery_resistance_rise", "battery", 25.0)
    _inject(r, 0, "regulator_efficiency_drop", "regulator", 0.25)
    for x in (p, b, r):
        _run(x, 0, 300)
    assert b.truth_c()["battery"] - p.truth_c()["battery"] > 0.3
    assert r.truth_c()["regulator"] - p.truth_c()["regulator"] > 3.0
    assert r.truth_c()["regulator"] - p.truth_c()["regulator"] > r.truth_c()["fpga"] - p.truth_c()["fpga"]
    p.on_event(0, Event("FAULT_CLEARED", Severity.INFO, "fdir", "", "", "", {"fault": "all"}))
    assert p.faults == []
