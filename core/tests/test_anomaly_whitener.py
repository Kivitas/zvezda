import numpy as np
import pytest
from test_anomaly_helpers import ar1

from zvezda.anomaly import Whitener


@pytest.mark.parametrize("phi", [0.0, 0.5, 0.8, 0.95])
def test_recovers_phi(phi):
    rng = np.random.default_rng(1)
    x = 3.0 + ar1(rng, 2000, phi, sigma=0.7)
    w = Whitener(warmup=2000)
    w.whiten_array(x)
    assert w.ready
    assert abs(w.phi - phi) < 0.05
    assert abs(w.sigma - 0.7) / 0.7 < 0.1
    assert abs(w.mu - 3.0) < 0.5


def test_default_warmup_recovers_phi():
    errs = []
    for seed in range(10):
        x = ar1(np.random.default_rng(seed), 300, 0.7)
        _mu, phi, _sigma = Whitener.fit(x)
        errs.append(phi - 0.7)
    assert abs(np.mean(errs)) < 0.05


def test_robust_to_outliers():
    rng = np.random.default_rng(2)
    x = ar1(rng, 1000, 0.6)
    x[::97] += 50.0  # glitches
    _mu, phi, sigma = Whitener.fit(x)
    assert abs(phi - 0.6) < 0.1
    assert 0.8 < sigma < 1.3


def test_innovations_standardised_and_white():
    rng = np.random.default_rng(3)
    x = ar1(rng, 6000, 0.9, sigma=2.0)
    w = Whitener(warmup=1000)
    z = w.whiten_array(x)
    z = z[~np.isnan(z)]
    assert len(z) == 5000
    assert abs(np.std(z) - 1.0) < 0.06
    r1 = np.corrcoef(z[:-1], z[1:])[0, 1]
    assert abs(r1) < 0.05


def test_frozen_after_warmup():
    w = Whitener(warmup=100)
    w.whiten_array(ar1(np.random.default_rng(4), 100, 0.5))
    params = (w.mu, w.phi, w.sigma)
    w.whiten_array(np.full(500, 10.0))  # a big fault does not move the model
    assert (w.mu, w.phi, w.sigma) == params


def test_warmup_returns_none_and_reset():
    w = Whitener(warmup=10)
    assert all(w.update(float(i % 3)) is None for i in range(10))
    assert w.ready and w.update(1.0) is not None
    w.reset()
    assert not w.ready and w.update(1.0) is None


def test_constant_warmup_has_sigma_floor():
    _mu, _phi, sigma = Whitener.fit(np.zeros(50))
    assert sigma > 0


def test_sigma_inflation():
    x = ar1(np.random.default_rng(5), 500, 0.5)
    a, b = Whitener(warmup=500), Whitener(warmup=500, sigma_inflation=1.05)
    a.whiten_array(x)
    b.whiten_array(x)
    assert b.sigma == pytest.approx(1.05 * a.sigma)
    with pytest.raises(ValueError):
        Whitener(sigma_inflation=0.9)
