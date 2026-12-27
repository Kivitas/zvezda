"""Report sections, markdown wording, JSON export, ground-truth reveal and status."""
import json
import re

import pytest

from zvezda.autopsy import STATUS_OPEN, Autopsy, IncidentReport
from zvezda.autopsy.report import (
    SECTION_CORRELATION,
    SECTION_GROUND_TRUTH,
    SECTION_HYPOTHESES,
    SECTION_MEASURED,
    SECTION_STATUS,
    SECTION_TIMELINE,
)
from zvezda.autopsy.synth import make_incident
from zvezda.messages import Envelope

CAUSAL = re.compile(r"caused by|\bcause[sd]?\b|because|due to|led to|result(?:ed|s)? in", re.IGNORECASE)


@pytest.fixture(scope="module")
def parasitic():
    inc = make_incident("parasitic_load", seed=0)
    meta = dict(inc.meta, t_limit_cross_us=inc.events[1].t_aligned_us + 96_000_000, limit_c=70.0)
    return inc, Autopsy().build(inc.events, inc.context, meta)


def _section(md: str, header: str) -> str:
    start = md.index(f"## {header}")
    nxt = md.find("\n## ", start + 3)
    return md[start: nxt if nxt >= 0 else len(md)]


def test_markdown_has_all_sections(parasitic):
    _, rep = parasitic
    md = rep.to_markdown()
    for h in (SECTION_MEASURED, SECTION_TIMELINE, SECTION_CORRELATION, SECTION_HYPOTHESES,
              SECTION_GROUND_TRUTH, SECTION_STATUS):
        assert f"## {h}" in md
    assert md.startswith("# ZVEZDA INCIDENT REPORT #INC-0001")
    assert "THERMAL ANOMALY — Power distribution" in md
    assert "Severity: HIGH" in md                     # FDIR load-shed event is HIGH
    assert "config 3f9a1c0" in md and "git 8d21e07" in md and "synth-0.mcap" in md
    assert "NOMINAL → SAFE" in md
    assert "first channel to fire" in md
    assert "would have fired at t0+96 s" in md
    assert STATUS_OPEN in md
    assert "UNKNOWN" in _section(md, SECTION_HYPOTHESES)


@pytest.mark.parametrize("fault", ["parasitic_load", "environment", "sensor_dropout", "harness_short",
                                   ["parasitic_load", {"fault": "probe_drift", "target": "panel_pz"}]])
def test_correlation_never_claims_cause(fault):
    inc = make_incident(fault, seed=1)
    rep = Autopsy().build(inc.events, inc.context, inc.meta)
    for line in rep.correlation:
        assert not CAUSAL.search(line), line
    assert not CAUSAL.search(_section(rep.to_markdown(), SECTION_CORRELATION))


def test_measured_facts_carry_graph_links(parasitic):
    _, rep = parasitic
    assert rep.measured
    first = [m for m in rep.measured if m["first_to_fire"]]
    assert len(first) == 1 and first[0]["channel"] == "power.bus_5v"
    for m in rep.measured:
        ln = m["link"]
        assert set(ln) == {"channel", "t_from_us", "t_to_us"} and ln["t_from_us"] < ln["t_to_us"]
        assert m["channel"] and "t_us" in m and "value" in m and "twin_value" in m and "band" in m
    reg = next(m for m in rep.measured if m["channel"] == "thermal.regulator" and m["kind"] == "thermal")
    assert reg["value"] > reg["band"][1] and reg["twin_value"] is not None
    pw = next(m for m in rep.measured if m["kind"] == "power")
    assert pw["twin_value"] == pytest.approx(6.2) and "+" in pw["text"]


def test_timeline_ordered_with_levels(parasitic):
    _, rep = parasitic
    ts = [e["t_us"] for e in rep.timeline]
    assert ts == sorted(ts)
    levels = {e["level"] for e in rep.timeline}
    assert {"L3", "L2"} <= levels
    assert rep.timeline[0]["code"] == "ANOM_CUSUM" and rep.timeline[0]["channel"] == "power.bus_5v"
    lim = [e for e in rep.timeline if e["kind"] == "limit"]
    assert lim and lim[0]["lead_s"] == pytest.approx(96.0)


def test_to_dict_is_json_serialisable(parasitic):
    _, rep = parasitic
    d = rep.to_dict()
    s = json.dumps(d)
    assert json.loads(s) == d
    for key in ("incident_id", "title", "severity", "measured", "timeline", "correlation", "hypotheses",
                "status", "provenance", "ground_truth"):
        assert key in d
    assert d["hypotheses"][0]["fault"] == "parasitic_load"
    assert {"fault", "prob", "evidence_for", "evidence_against"} <= set(d["hypotheses"][0])


def test_ground_truth_only_when_revealed():
    inc = make_incident("parasitic_load", seed=2, reveal=False)
    rep = Autopsy().build(inc.events, inc.context, inc.meta)
    assert rep.ground_truth is None
    assert "ground_truth" not in rep.to_dict()
    md = rep.to_markdown()
    assert SECTION_GROUND_TRUTH not in md
    assert "FAULT_INJECTED" not in md                  # injection markers hidden too
    rep2 = Autopsy().build(inc.events, inc.context, dict(inc.meta, reveal=True))
    assert rep2.ground_truth == "parasitic_load(bus_5v, 1.7)"
    assert SECTION_GROUND_TRUTH in rep2.to_markdown()


def test_status_confirmation_rules():
    inc = make_incident("environment", seed=0)
    a = Autopsy()
    rep = a.build(inc.events, inc.context, inc.meta)
    assert rep.top.fault == "environment" and rep.top.prob > 0.9
    assert rep.status == STATUS_OPEN and not rep.confirmed          # high prob but not confirmed
    rep_c = a.build(inc.events, inc.context, dict(inc.meta, confirmed=True))
    assert rep_c.confirmed and rep_c.status.startswith("ROOT CAUSE CONFIRMED")
    rep_alias = a.build(inc.events, inc.context, dict(inc.meta, confirmed="eclipse_exit_shock"))
    assert rep_alias.confirmed
    rep_wrong = a.build(inc.events, inc.context, dict(inc.meta, confirmed="parasitic_load"))
    assert not rep_wrong.confirmed and rep_wrong.status == STATUS_OPEN
    low = make_incident(["parasitic_load", {"fault": "probe_drift", "target": "panel_pz"}], seed=0)
    rep_low = a.build(low.events, low.context, dict(low.meta, confirmed=True))
    assert rep_low.top.prob <= 0.9 and not rep_low.confirmed


def test_titles():
    a = Autopsy()
    for fault, title in [("environment", "THERMAL ANOMALY — Panels / environment"),
                         ("sensor_dropout", "TELEMETRY GAP — Power distribution"),
                         ("heatsink_degraded", "THERMAL ANOMALY — Avionics (FPGA)")]:
        inc = make_incident(fault, seed=0)
        assert a.build(inc.events, inc.context, inc.meta).title == title


def test_roundtrip_through_envelope_dicts():
    """Replayed envelopes (to_dict/from_dict, as the recorder stores them) give the same report."""
    inc = make_incident("battery_resistance_rise", seed=0)
    ev = [Envelope.from_dict(e.to_dict()) for e in inc.events]
    ctx = [Envelope.from_dict(e.to_dict()) for e in inc.context]
    a = Autopsy()
    assert a.build(ev, ctx, inc.meta).to_dict() == a.build(inc.events, inc.context, inc.meta).to_dict()
    assert isinstance(a.build(ev, ctx, inc.meta), IncidentReport)
