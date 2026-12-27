"""Synthetic incidents -> ranking: per-fault top-1, compound, unknown, determinism."""
import pytest

from zvezda.autopsy import UNKNOWN, Autopsy
from zvezda.autopsy.synth import make_incident


@pytest.fixture(scope="module")
def autopsy():
    return Autopsy()


SINGLE = [
    ("parasitic_load", "bus_5v", 1.7),
    ("parasitic_load", "bus_3v3", 0.8),
    ("heatsink_degraded", "fpga", 6.0),
    ("heatsink_degraded", "radio", 3.0),
    ("probe_drift", "mcu", 0.03),
    ("probe_drift", "radio", -0.02),
    ("sensor_stuck", "mcu", 0.0),
    ("sensor_noise_burst", "radio", 10.0),
    ("sensor_dropout", "regulator", 20.0),
    ("battery_resistance_rise", "battery", 4.0),
    ("regulator_efficiency_drop", "regulator", 6.0),
    ("environment", "exterior", 5.0),
    ("environment", "exterior", -4.0),
]


@pytest.mark.parametrize("seed", [0, 1])
@pytest.mark.parametrize(("fault", "target", "mag"), SINGLE)
def test_single_fault_top1(autopsy, fault, target, mag, seed):
    inc = make_incident({"fault": fault, "target": target, "magnitude": mag}, seed=seed)
    rep = autopsy.build(inc.events, inc.context, inc.meta)
    assert rep.top.fault == fault, [(h.fault, round(h.prob, 3)) for h in rep.hypotheses[:4]]
    assert abs(sum(h.prob for h in rep.hypotheses) - 1.0) < 1e-9
    assert rep.prob(UNKNOWN) < 0.2


@pytest.mark.parametrize("seed", [0, 1, 2])
@pytest.mark.parametrize("drift_target", ["panel_pz", "mcu", "payload"])
def test_compound_parasitic_plus_probe_drift_both_in_top3(autopsy, seed, drift_target):
    inc = make_incident(["parasitic_load", {"fault": "probe_drift", "target": drift_target}], seed=seed)
    rep = autopsy.build(inc.events, inc.context, inc.meta)
    top3 = rep.ranked[:3]
    assert "parasitic_load" in top3 and "probe_drift" in top3, rep.ranked[:4]
    assert len(rep.components) == 2


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_out_of_library_pattern_ranks_unknown(autopsy, seed):
    # harness short: power BELOW commanded, node COOLER than twin, plus an out-of-range reading
    inc = make_incident("harness_short", seed=seed)
    rep = autopsy.build(inc.events, inc.context, inc.meta)
    assert rep.top.fault == UNKNOWN, [(h.fault, round(h.prob, 3)) for h in rep.hypotheses[:4]]


def test_evidence_for_and_against_in_plain_words(autopsy):
    inc = make_incident("parasitic_load", seed=3)
    rep = autopsy.build(inc.events, inc.context, inc.meta)
    top = rep.top
    assert top.fault == "parasitic_load"
    assert any("power above commanded" in e for e in top.evidence_for)
    hs = next(h for h in rep.hypotheses if h.fault == "heatsink_degraded")
    assert any("power channels within band" in e and "power above commanded" in e for e in hs.evidence_against)


def test_fault_injection_markers_are_not_evidence(autopsy):
    inc = make_incident("heatsink_degraded", seed=4)
    rep1 = autopsy.build(inc.events, inc.context, inc.meta)
    ctx = [e for e in inc.context if not (e.type == "event" and e.payload.code.startswith("FAULT_"))]
    rep2 = autopsy.build(inc.events, ctx, inc.meta)
    assert [(h.fault, h.prob) for h in rep1.hypotheses] == [(h.fault, h.prob) for h in rep2.hypotheses]


def test_deterministic(autopsy):
    inc_a = make_incident(["parasitic_load", {"fault": "probe_drift", "target": "panel_pz"}], seed=7)
    inc_b = make_incident(["parasitic_load", {"fault": "probe_drift", "target": "panel_pz"}], seed=7)
    ra = autopsy.build(inc_a.events, inc_a.context, inc_a.meta)
    rb = autopsy.build(inc_b.events, inc_b.context, inc_b.meta)
    rc = Autopsy().build(list(reversed(inc_a.events)), list(reversed(inc_a.context)), inc_a.meta)
    assert ra.to_dict() == rb.to_dict() == rc.to_dict()
    assert ra.to_markdown() == rc.to_markdown()


def test_empty_incident_is_unknown(autopsy):
    rep = autopsy.build([], [], {"incident_id": "INC-0000"})
    assert rep.top.fault == UNKNOWN and rep.top.prob == 1.0
    assert rep.to_markdown()


def test_only_applied_load_commands_count_as_load_changes(autopsy):
    """A blocked / clamped request (not from the supervisor) is not a commanded load change (finding 9)."""
    from zvezda.autopsy.features import IncidentData
    from zvezda.messages import Envelope, LoadCommand, SourceKind

    inc = make_incident("heatsink_degraded", seed=4)
    t = inc.events[0].t_aligned_us
    req = Envelope("ground.ops", SourceKind.GROUND, 1, t - 10_000_000, LoadCommand(group="payload", power_w=9.0))
    data = IncidentData.parse(inc.events, [*inc.context, req], autopsy.lib, inc.meta)
    assert data.load_changes() == []
    data = IncidentData.parse(inc.events, [*inc.context, req], autopsy.lib, {**inc.meta, "load_sources": None})
    assert [g for _, g, _, _ in data.load_changes()] == ["payload"]


def test_secondary_source_channel_maps_to_its_node(autopsy):
    """thermal.<node>@<source> alarms are thermal alarms on <node> (one node, not a new one)."""
    import dataclasses

    from zvezda.autopsy.features import IncidentData

    inc = make_incident("heatsink_degraded", seed=4)
    ev = inc.events[0]
    ir = dataclasses.replace(ev, seq=ev.seq + 10_000,
                             payload=dataclasses.replace(ev.payload, channel=ev.payload.channel + "@ir_array"))
    data = IncidentData.parse([*inc.events, ir], inc.context, autopsy.lib, inc.meta)
    nodes = {a.node for a in data.alarms if a.cls == "thermal"}
    assert ev.payload.channel.split(".", 1)[1] in nodes and not any("@" in (n or "") for n in nodes)
