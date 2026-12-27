import math

import numpy as np
import pytest
from test_anomaly_helpers import ar1

from zvezda.anomaly import delay_far_curve, false_alarm_rate, lead_time, poisson_upper


def test_lead_time():
    assert lead_time(100.0, 160.0) == 60.0
    assert lead_time(200.0, 160.0) == -40.0
    assert lead_time(None, 160.0) is None
    assert lead_time(5.0, None) == math.inf


def test_false_alarm_rate_exact_poisson():
    r = false_alarm_rate([], 1.0)
    assert r.count == 0 and r.rate_per_h == 0.0
    assert r.upper95_per_h == pytest.approx(-math.log(0.05), rel=1e-9)  # 2.996 /h
    r = false_alarm_rate([1.0, 2.0, 3.0], 10.0)
    assert r.rate_per_h == pytest.approx(0.3)
    assert r.upper95_per_h == pytest.approx(7.7537 / 10.0, rel=1e-3)  # chi2(.95, 8)/2
    assert poisson_upper(0, 0.9) == pytest.approx(-math.log(0.1))
    with pytest.raises(ValueError):
        false_alarm_rate([], 0.0)


def test_delay_far_curve_monotone():
    rng = np.random.default_rng(21)
    clean = [ar1(rng, 4000, 0.8) for _ in range(3)]
    faults = []
    for _ in range(8):
        x = ar1(rng, 1200, 0.8)
        x[500:] += 4.0  # AR(1) whitening attenuates a persistent step by (1 - phi)
        faults.append((x, 500))
    hs = [2.0, 4.0, 6.0, 9.0]
    pts = delay_far_curve(clean, faults, hs, k=0.5, warmup=300)
    far = [p.far_per_h for p in pts]
    dly = [p.median_delay_s for p in pts]
    assert far == sorted(far, reverse=True) and far[0] > far[-1]
    assert dly == sorted(dly) and dly[0] < dly[-1]
    assert all(p.missed_frac == 0.0 for p in pts)
    assert pts[0].design_arl0_s < pts[-1].design_arl0_s
    assert all(p.far_upper95_per_h >= p.far_per_h for p in pts)


def test_delay_far_curve_rejects_onset_in_warmup():
    with pytest.raises(ValueError):
        delay_far_curve([], [(np.zeros(500), 10)], [4.0], warmup=300)
