"""Scenario files and loader."""
import pytest

from zvezda.sim import FAULT_NAMES, Scenario, list_scenarios, load_scenario


def test_all_scenarios_load_with_ground_truth_and_duration():
    scs = {s.id: s for s in list_scenarios()}
    for sid in ("nominal", "parasitic_load", "heatsink_degraded", "probe_drift", "sensor_stuck", "cfs1"):
        assert sid in scs
    assert list_scenarios()[0].id == "nominal"
    assert scs["nominal"].duration_s == 3600 and not scs["nominal"].events and not scs["nominal"].ground_truth
    for s in scs.values():
        assert s.duration_s > 0 and s.name and s.description
        assert set(s.summary()) == {"id", "name", "description", "duration_s"}
        for ev in s.events:
            if ev.action == "inject":
                assert ev.args["fault"] in FAULT_NAMES
        injected = {ev.args["fault"] for ev in s.events if ev.action == "inject"}
        assert injected == {g["fault"] for g in s.ground_truth}


def test_cfs1_timeline():
    s = load_scenario("cfs1")
    seq = [(ev.t_s, ev.args["fault"]) for ev in s.events]
    assert seq == [(0, "probe_drift"), (60, "sensor_noise_burst"), (120, "parasitic_load"),
                   (180, "regulator_efficiency_drop"), (240, "battery_resistance_rise")]
    assert s.events[2].args["target"] == "bus_5v"


def test_loader_rejects_bad_scenarios():
    with pytest.raises(KeyError):
        load_scenario("no_such_scenario")
    with pytest.raises(ValueError):
        Scenario.from_dict({"id": "x", "events": [{"t_s": 1, "action": "explode"}]})
    with pytest.raises(ValueError):
        Scenario.from_dict({"id": "x", "events": [{"t_s": 1, "action": "inject", "fault": "gremlins"}]})
    with pytest.raises(ValueError):
        Scenario.from_dict({"id": "x", "events": [{"action": "inject", "fault": "probe_drift"}]})
    s = Scenario.from_dict({"id": "x", "duration_s": 5,
                            "events": [{"t_s": 3, "action": "clear", "fault": "all"},
                                       {"t_s": 1, "action": "inject", "fault": "probe_drift", "target": "mcu"}]})
    assert [e.t_s for e in s.events] == [1, 3]       # sorted by time
