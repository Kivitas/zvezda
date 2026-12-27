import math

import numpy as np
import pytest

from zvezda.anomaly import Cusum, Ewma, cusum_arl, cusum_arl1, design_cusum, design_ewma, ewma_arl


def test_design_cusum_matches_target():
    for arl0 in (200, 1e4, 1e6):
        k, h = design_cusum(arl0, 1.0)
        assert k == 0.5
        assert cusum_arl(k, h) == pytest.approx(arl0, rel=1e-6)
    # known value: two-sided k=0.5 h=4 -> one-sided ARL0 ~ 336 (Siegmund), two-sided ~168
    assert cusum_arl(0.5, 4.0) == pytest.approx(168.0, rel=0.02)
    # bigger target -> bigger h; ARL1 smaller than ARL0
    k, h = design_cusum(1e6, 1.0)
    assert 12.0 < h < 13.5
    assert 20 < cusum_arl1(k, h, 1.0) < 30


def test_design_cusum_too_small():
    with pytest.raises(ValueError):
        design_cusum(1.01, 1.0)


def _run_lengths(det_factory, rng, n_alarms, shift=0.0, max_n=2_000_000):
    lengths = []
    det = det_factory()
    n = 0
    z = rng.normal(shift, 1.0, max_n)
    for i in range(max_n):
        n += 1
        if det.update(float(z[i]), i):
            lengths.append(n)
            n = 0
            det.reset()
            if len(lengths) >= n_alarms:
                break
    return np.array(lengths)


def test_cusum_in_control_arl_matches_design():
    k, h = design_cusum(200, 1.0)
    rl = _run_lengths(lambda: Cusum(k, h), np.random.default_rng(10), 600)
    assert 100 < rl.mean() < 400  # within 2x of design
    assert rl.mean() == pytest.approx(200, rel=0.25)


def test_cusum_detects_1sigma_step_within_expected_delay():
    k, h = design_cusum(1e4, 1.0)
    expected = cusum_arl1(k, h, 1.0)
    rl = _run_lengths(lambda: Cusum(k, h), np.random.default_rng(11), 300, shift=1.0)
    assert rl.mean() == pytest.approx(expected, rel=0.25)
    rl_neg = _run_lengths(lambda: Cusum(k, h), np.random.default_rng(12), 300, shift=-1.0)
    assert rl_neg.mean() == pytest.approx(expected, rel=0.25)


def test_cusum_direction_onset_and_debounce():
    c = Cusum(0.5, 5.0)
    alarms = []
    for i in range(100):
        alarms += c.update(0.0, i)
    for i in range(100, 300):
        alarms += c.update(2.0, i)
    assert len(alarms) == 1 and alarms[0].direction == "+"
    assert alarms[0].first_t_us == 100  # sample after last zero
    assert alarms[0].stat > 5.0 and alarms[0].threshold == 5.0
    # back to normal: stat decays below h/2, re-arms, new fault gives a second alarm
    for i in range(300, 900):
        alarms += c.update(0.0, i)
    for i in range(900, 950):
        alarms += c.update(-2.0, i)
    assert [a.direction for a in alarms] == ["+", "-"]


def test_ewma_design_and_arl():
    # Lucas & Saccucci table: lam=0.1, L=2.814 -> ARL0 ~ 500
    assert ewma_arl(0.1, 2.814) == pytest.approx(500, rel=0.03)
    L = design_ewma(1e6, 0.02)
    assert ewma_arl(0.02, L) == pytest.approx(1e6, rel=1e-4)
    assert ewma_arl(0.02, L, 0.5) < 150


def test_ewma_in_control_arl_matches_design():
    lam = 0.2
    L = design_ewma(300, lam)
    rl = _run_lengths(lambda: Ewma(lam, L), np.random.default_rng(13), 600)
    assert rl.mean() == pytest.approx(300, rel=0.3)


def test_ewma_alarm_fields():
    e = Ewma(0.1, 3.0)
    alarms = []
    for i in range(50):
        alarms += e.update(0.0, i)
    for i in range(50, 120):
        alarms += e.update(-1.5, i)
    assert len(alarms) == 1
    a = alarms[0]
    assert a.direction == "-" and a.first_t_us == 50
    assert a.stat > a.threshold == pytest.approx(3.0 * math.sqrt(0.1 / 1.9))


def test_ewma_exact_limits_tighter_at_start():
    e = Ewma(0.1, 3.0, exact_limits=True)
    e.update(0.0, 0)
    assert e.limit() < 3.0 * e.sigma_w
