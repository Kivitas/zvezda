"""TimeSync against simulated clocks and links: the reported uncertainty must be honest."""
import numpy as np
import pytest

from zvezda.hw.timesync import TimeSync

OFFSET_US = 1_234_567_890


def device(t_ground_us: float, drift_ppm: float, boot_us: float = OFFSET_US) -> int:
    """Device reading at ground time ``t``: the device booted ``boot_us`` of ground time ago."""
    return int((t_ground_us + boot_us) * (1 + drift_ppm * 1e-6))


def exchange(ts, rng, t, drift, *, base=1500.0, jitter=2000.0, spike_p=0.0, spike=200_000.0,
             asym=0.0, boot=OFFSET_US):
    d = [base + rng.exponential(jitter), base + asym + rng.exponential(jitter)]
    for i in range(2):
        if rng.random() < spike_p:
            d[i] += spike
    proc = 300.0
    t1 = int(t)
    t2 = device(t1 + d[0], drift, boot)
    t3 = device(t1 + d[0] + proc, drift, boot)
    t4 = int(t1 + d[0] + proc + d[1])
    ts.add_sample(t1, t2, t3, t4)


def evaluate(drift, *, seed, period_s=5.0, duration_s=900.0, **link):
    """(absolute errors, uncertainties) of samples stamped between the exchanges."""
    ts, rng = TimeSync(), np.random.default_rng(seed)
    err, unc = [], []
    t = 10e6
    while t < duration_s * 1e6:
        exchange(ts, rng, t, drift, **link)
        for frac in rng.random(5):
            truth = t + frac * period_s * 1e6
            aligned, u = ts.to_aligned(device(truth, drift))
            err.append(abs(aligned - truth))
            unc.append(u)
        t += period_s * 1e6
    return np.array(err), np.array(unc), ts


@pytest.mark.parametrize("drift,link", [
    (50.0, {}),
    (-50.0, {}),
    (50.0, {"jitter": 8000.0}),
    (50.0, {"spike_p": 0.1}),
    (50.0, {"asym": 6000.0}),               # constant path asymmetry: not observable, must be covered
    (50.0, {"spike_p": 0.6}),
])
def test_uncertainty_is_honest_and_small(drift, link):
    for seed in range(4):
        err, unc, ts = evaluate(drift, seed=seed, **link)
        assert np.mean(err <= unc) >= 0.95
        if link.get("spike_p", 0) <= 0.1 and not link.get("asym"):
            assert np.median(err) < 1500 and np.median(unc) < 10_000     # plan 5.3: 1-10 ms
        assert ts.resets == 0


def test_drift_is_estimated():
    _, _, ts = evaluate(50.0, seed=1)
    assert ts.drift_ppm == pytest.approx(50.0, abs=10.0)


def test_200ms_spikes_are_excluded_from_the_fit():
    err, unc, _ = evaluate(50.0, seed=2, spike_p=0.2)
    assert np.percentile(err[50:], 99) < 5000 and np.percentile(unc[50:], 99) < 20_000


def test_unsynced_and_rejected_samples():
    ts = TimeSync()
    assert ts.to_aligned(1000) is None and not ts.synced
    assert not ts.add_sample(100, 50, 40, 200)                 # node sends before it receives
    assert not ts.add_sample(100, 50, 60, 90)                  # ground receives before it sends
    assert not ts.add_sample(0, 50, 60, 20_000_000)            # far too slow
    assert ts.rejected == 3


def test_uncertainty_grows_without_new_samples():
    _, _, ts = evaluate(50.0, seed=3, duration_s=300)
    near = ts.to_aligned(device(300e6, 50.0))[1]
    assert ts.to_aligned(device(3900e6, 50.0))[1] > near + 1000


@pytest.mark.parametrize("how", ["data", "sync"])
def test_reboot_resets_the_estimate(how):
    ts, rng = TimeSync(), np.random.default_rng(0)
    for k in range(20):
        exchange(ts, rng, 10e6 + k * 5e6, 50.0)
    reboot = 115e6                      # the node restarts: its clock starts from 0 again
    if how == "data":
        assert ts.observe_device_time(device(reboot + 1e6, 50.0, -reboot))
        assert ts.to_aligned(device(reboot + 1e6, 50.0, -reboot)) is None
    exchange(ts, rng, reboot + 2e6, 50.0, boot=-reboot)
    assert ts.resets == 1
    truth = reboot + 3e6
    aligned, u = ts.to_aligned(device(truth, 50.0, -reboot))
    assert abs(aligned - truth) <= u


def test_forward_clock_step_is_detected():
    ts, rng = TimeSync(), np.random.default_rng(0)
    for k in range(20):
        exchange(ts, rng, 10e6 + k * 5e6, 0.0)
    for k in range(20, 24):
        exchange(ts, rng, 10e6 + k * 5e6, 0.0, boot=OFFSET_US + 3_000_000)
    assert ts.resets == 1
    aligned, u = ts.to_aligned(device(130e6, 0.0, OFFSET_US + 3_000_000))
    assert abs(aligned - 130e6) <= u
