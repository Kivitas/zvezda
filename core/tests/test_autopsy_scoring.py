"""score(): top-1/top-3, confusion incl. UNKNOWN, calibration bins."""
import pytest

from zvezda.autopsy import UNKNOWN, Autopsy, score
from zvezda.autopsy.synth import make_incident


def _rep(*pairs):
    return {"hypotheses": [{"fault": f, "prob": p} for f, p in pairs]}


def test_score_maths():
    reports = [
        _rep(("parasitic_load", 0.7), ("heatsink_degraded", 0.2), (UNKNOWN, 0.1)),      # hit
        _rep(("heatsink_degraded", 0.6), ("probe_drift", 0.3), (UNKNOWN, 0.1)),          # miss, top3 hit
        _rep((UNKNOWN, 0.8), ("parasitic_load", 0.15), ("probe_drift", 0.05)),           # out-of-library -> hit
        _rep(("parasitic_load", 0.5), ("probe_drift", 0.4), (UNKNOWN, 0.1)),             # compound
        _rep(("environment", 0.9), (UNKNOWN, 0.1)),                                       # alias hit
    ]
    truths = [
        "parasitic_load",
        {"fault": "probe_drift", "target": "mcu"},
        "heater_stuck_on",                       # not in library -> UNKNOWN
        ["parasitic_load", "probe_drift"],
        "eclipse_exit_shock",
    ]
    s = score(reports, truths)
    assert s["n"] == 5
    assert s["top1"] == pytest.approx(4 / 5)
    assert s["top3"] == pytest.approx(5 / 5)
    c = s["confusion"]
    assert c["parasitic_load"]["parasitic_load"] == 2          # case 1 + compound row
    assert c["probe_drift"]["heatsink_degraded"] == 1
    assert c["probe_drift"]["parasitic_load"] == 1             # compound row for probe_drift
    assert c[UNKNOWN][UNKNOWN] == 1
    assert c["environment"]["environment"] == 1
    assert sum(sum(r.values()) for r in c.values()) == 6
    cal = s["calibration"]
    assert len(cal) == 10 and cal[0]["lo"] == 0.0 and cal[-1]["hi"] == 1.0
    n_classes = len(c)
    assert sum(b["n"] for b in cal) == 5 * n_classes
    top_bin = cal[9]                                           # p in [0.9, 1.0]: environment 0.9
    assert top_bin["n"] == 1 and top_bin["hit_rate"] == 1.0 and top_bin["mean_pred"] == pytest.approx(0.9)
    b7 = cal[7]                                                # 0.7 (hit), 
    assert b7["n"] == 1 and b7["hit_rate"] == 1.0
    b6 = cal[6]                                                # 0.6 heatsink (miss)
    assert b6["n"] == 1 and b6["hit_rate"] == 0.0
    assert 0.0 <= s["brier"] <= 2.0 and 0.0 <= s["ece"] <= 1.0


def test_score_length_mismatch():
    with pytest.raises(ValueError):
        score([_rep((UNKNOWN, 1.0))], [])


def test_score_on_synthetic_batch_meets_plan_targets():
    a = Autopsy()
    faults = ["parasitic_load", "heatsink_degraded", "probe_drift", "sensor_stuck", "sensor_noise_burst",
              "sensor_dropout", "battery_resistance_rise", "regulator_efficiency_drop", "environment",
              "harness_short"]
    reps, gts = [], []
    for f in faults:
        inc = make_incident(f, seed=11)
        reps.append(a.build(inc.events, inc.context, inc.meta))
        gts.append(inc.truth)
    s = score(reps, gts)
    assert s["top1"] >= 0.7 and s["top3"] >= 0.9          # plan.md §13 targets
    assert s["confusion"][UNKNOWN][UNKNOWN] == 1
    s2 = score([r.to_dict() for r in reps], gts)          # dicts work too
    assert s2["top1"] == s["top1"]
