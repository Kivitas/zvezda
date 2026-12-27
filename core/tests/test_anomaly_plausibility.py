import numpy as np

from zvezda.anomaly import RangeCheck, RateCheck, SeqGapCheck, StuckCheck

S = 1_000_000


def test_stuck_rearms_and_needs_full_window():
    rng = np.random.default_rng(0)
    c = StuckCheck(window_s=10.0, eps=1e-10)
    alarms = []
    t = 0
    for seg, stuck in ((50, True), (200, False), (200, True)):
        for _ in range(seg):
            alarms += c.check(t, 1.0 if stuck else float(rng.normal()))
            t += S // 10
    # first 5 s stuck segment is shorter than the window -> no alarm; second -> one alarm
    assert len(alarms) == 1
    assert alarms[0].code == "PLAUS_STUCK" and alarms[0].direction == "-"
    assert alarms[0].first_t_us == 250 * S // 10


def test_stuck_tiny_noise_is_not_stuck():
    c = StuckCheck(window_s=5.0, eps=1e-10)
    rng = np.random.default_rng(1)
    out = []
    for i in range(500):
        out += c.check(i * S // 10, 20.0 + 1e-3 * rng.normal())
    assert out == []


def test_range_and_rate_rearm():
    r = RangeCheck(0.0, 10.0)
    seq = [5, 11, 12, 5, -1]
    out = [a for i, v in enumerate(seq) for a in r.check(i, float(v))]
    assert [(a.direction, a.threshold) for a in out] == [("+", 10.0), ("-", 0.0)]
    assert RangeCheck(0.0, 1.0).check(9, float("nan"))[0].extra["nonfinite"]
    q = RateCheck(1.0)
    vals = [0, 0.01, 5, 5.01, 5.02, 0]
    out = [a for i, v in enumerate(vals) for a in q.check(i * S // 10, float(v))]
    assert [a.direction for a in out] == ["+", "-"]
    assert abs(out[0].stat - 49.9) < 1e-9 and out[0].first_t_us == S // 10


def test_seq_gap_restart_not_alarmed():
    g = SeqGapCheck()
    out = []
    for s in (1, 2, 3, 7, 8, 1, 2, 4):
        out += g.check("a", s, s)
    assert [a.stat for a in out] == [3.0, 1.0]
    assert g.restarts == {"a": 1}
    assert g.check("b", 10, 0) == []
