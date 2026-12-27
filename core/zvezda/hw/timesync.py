"""NTP-style time sync of a node's free-running microsecond clock to the ground timeline.

One exchange gives four stamps: ground send ``t1``, node receive ``t2``, node send ``t3``, ground
receive ``t4``. With ``theta`` = ground time - device time::

    theta_est = ((t1 - t2) + (t4 - t3)) / 2        rtt = (t4 - t1) - (t3 - t2)

Both one-way delays are >= 0, so ``theta`` lies within ``theta_est +- rtt / 2`` however
asymmetric the path is. That hard bound is the basis of the reported uncertainty.

The estimator keeps a window of samples, fits offset and drift by weighted linear regression to
the lowest-RTT subset (delay spikes are left out), and reports::

    u(t) = weighted mean half-RTT + 2 * residual scatter / sqrt(n) + drift sigma * |t - t_centre|

Before the drift can be fitted (too short a span) the drift term is the crystal prior.
The window is dropped when the device clock goes backwards (reboot, counter rollover) or when
several samples in a row contradict the model (clock stepped).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

PRIOR_DRIFT = 100e-6          # |drift| assumed before it is measured (ESP32 crystal: tens of ppm)
MAX_DRIFT = 500e-6
MIN_DRIFT_SIGMA = 2e-6
MIN_DRIFT_SPAN_US = 20_000_000
STAMP_US = 2.0                # quantisation / stamping granularity
NEGATIVE_RTT_US = 2000.0      # stamping jitter can make a very fast exchange look negative
MAX_UNCERTAINTY_US = 4_000_000_000


@dataclass(frozen=True)
class SyncSample:
    t_dev_us: float     # midpoint of the node's receive / send stamps
    theta_us: float     # ground - device
    half_rtt_us: float


@dataclass(frozen=True)
class _Fit:
    x0: float           # centre, device time
    theta0: float
    drift: float        # d theta / d t_dev
    base_us: float      # uncertainty at the centre
    drift_sigma: float


class TimeSync:
    """Offset + drift estimate for one node.

    Args:
        window: samples kept.
        best_fraction: share of lowest-RTT samples used for the fit (at least ``min_fit``).
        max_rtt_us: exchanges slower than this are ignored.
        reboot_back_us: device time going back by more than this resets the estimate.
    """

    def __init__(self, window: int = 64, best_fraction: float = 0.35, min_fit: int = 6,
                 max_rtt_us: float = 5_000_000, reboot_back_us: int = 2_000_000) -> None:
        self.window = int(window)
        self.best_fraction = float(best_fraction)
        self.min_fit = int(min_fit)
        self.max_rtt_us = float(max_rtt_us)
        self.reboot_back_us = int(reboot_back_us)
        self.resets = 0
        self.rejected = 0
        self._samples: deque[SyncSample] = deque(maxlen=self.window)
        self._fit: _Fit | None = None
        self._bad: list[SyncSample] = []
        self._max_dev_us: int | None = None
        self.last_rtt_us: float | None = None

    # ------------------------------------------------------------------ inputs
    def reset(self) -> None:
        self._samples.clear()
        self._bad.clear()
        self._fit = None
        self._max_dev_us = None
        self.resets += 1

    def observe_device_time(self, t_dev_us: int) -> bool:
        """Feed any device stamp; returns True if the clock went backwards and the estimate was reset."""
        went_back = self._max_dev_us is not None and t_dev_us < self._max_dev_us - self.reboot_back_us
        if went_back:
            self.reset()
        if self._max_dev_us is None or t_dev_us > self._max_dev_us:
            self._max_dev_us = int(t_dev_us)
        return went_back

    def add_sample(self, t1_us: int, t2_us: int, t3_us: int, t4_us: int) -> bool:
        """Add one exchange; False if it is nonsensical or too slow."""
        rtt = (t4_us - t1_us) - (t3_us - t2_us)
        if t4_us < t1_us or t3_us < t2_us or rtt < -NEGATIVE_RTT_US or rtt > self.max_rtt_us:
            self.rejected += 1
            return False
        self.observe_device_time(t2_us)
        self.observe_device_time(t3_us)
        rtt = abs(float(rtt))          # a slightly negative value measures the stamping error
        self.last_rtt_us = rtt
        s = SyncSample((t2_us + t3_us) / 2, ((t1_us - t2_us) + (t4_us - t3_us)) / 2, rtt / 2)
        if self._fit is not None:
            theta, u = self._theta(s.t_dev_us)
            if abs(s.theta_us - theta) > s.half_rtt_us + u + 1000.0:
                self._bad.append(s)
                if len(self._bad) < 3:
                    return True
                bad = list(self._bad)          # the clock stepped: start again from the new samples
                self.reset()
                self._max_dev_us = int(t3_us)
                self._samples.extend(bad)
                self._refit()
                return True
        self._bad.clear()
        self._samples.append(s)
        self._refit()
        return True

    # ------------------------------------------------------------------ fit
    def _refit(self) -> None:
        n = len(self._samples)
        k = min(n, max(self.min_fit, math.ceil(n * self.best_fraction)))
        best = sorted(self._samples, key=lambda s: s.half_rtt_us)[:k]
        # faster exchanges count more, but by at most 4x: one lucky sample must not carry the fit alone
        ref = max(best[len(best) // 2].half_rtt_us, 200.0)
        w = [1.0 / (s.half_rtt_us + ref) ** 2 for s in best]
        sw = sum(w)
        w = [v / sw for v in w]
        x0 = sum(wi * s.t_dev_us for wi, s in zip(w, best))
        y0 = sum(wi * s.theta_us for wi, s in zip(w, best))
        half = sum(wi * s.half_rtt_us for wi, s in zip(w, best))
        var_x = sum(wi * (s.t_dev_us - x0) ** 2 for wi, s in zip(w, best))
        n_eff = 1.0 / sum(v * v for v in w)
        span = max(s.t_dev_us for s in best) - min(s.t_dev_us for s in best)
        drift, drift_sigma = 0.0, PRIOR_DRIFT
        fitted = k >= 4 and n_eff > 2.5 and span >= MIN_DRIFT_SPAN_US and var_x > 0
        if fitted:
            sxy = sum(wi * (s.t_dev_us - x0) * (s.theta_us - y0) for wi, s in zip(w, best))
            drift = max(-MAX_DRIFT, min(MAX_DRIFT, sxy / var_x))
        res2 = sum(wi * (s.theta_us - y0 - drift * (s.t_dev_us - x0)) ** 2 for wi, s in zip(w, best))
        if fitted:
            se = math.sqrt(res2 * n_eff / max(n_eff - 2.0, 0.5) / (n_eff * var_x))
            drift_sigma = min(PRIOR_DRIFT, max(MIN_DRIFT_SIGMA, 2.0 * se))
        base = half + 2.0 * math.sqrt(res2 / n_eff) + STAMP_US
        self._fit = _Fit(x0, y0, drift, base, drift_sigma)

    def _theta(self, t_dev_us: float) -> tuple[float, float]:
        f = self._fit
        assert f is not None
        dt = t_dev_us - f.x0
        return f.theta0 + f.drift * dt, f.base_us + f.drift_sigma * abs(dt)

    # ------------------------------------------------------------------ outputs
    def to_aligned(self, t_dev_us: int) -> tuple[int, int] | None:
        """``(t_aligned_us, uncertainty_us)`` for a device stamp; None until the first sample."""
        if self._fit is None:
            return None
        theta, u = self._theta(t_dev_us)
        return max(0, round(t_dev_us + theta)), int(min(MAX_UNCERTAINTY_US, math.ceil(u)))

    @property
    def synced(self) -> bool:
        return self._fit is not None

    @property
    def n_samples(self) -> int:
        return len(self._samples)

    @property
    def drift_ppm(self) -> float:
        """Device clock rate error (positive = device runs fast)."""
        return 0.0 if self._fit is None else -self._fit.drift * 1e6

    def offset_us(self, t_dev_us: int) -> float | None:
        """Ground - device at ``t_dev_us``."""
        return None if self._fit is None else self._theta(t_dev_us)[0]

    @property
    def min_rtt_us(self) -> float | None:
        return 2 * min(s.half_rtt_us for s in self._samples) if self._samples else None
