"""Detection metrics (plan section 13).

* :func:`lead_time` — ``t_limit_cross - t_detect`` (positive = detected before the red limit).
* :func:`false_alarm_rate` — alarms per hour with an **exact** one-sided Poisson
  95 % upper bound ``chi2.ppf(0.95, 2(n+1)) / 2 / T`` (n = 0 in 1 h gives 2.996/h,
  the "zero in one hour only proves < 3/h" rule from plan section 7).
* :func:`delay_far_curve` — sweep the CUSUM threshold ``h`` over residual traces
  without faults (false alarms/h) and with faults (detection delay), for the
  README delay-vs-FAR plot.
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np
from scipy.stats import chi2

from .detectors import cusum_arl
from .whitening import Whitener


def lead_time(t_detect: float | None, t_limit_cross: float | None) -> float | None:
    """Detection lead time ``t_limit_cross - t_detect`` in the units given.

    Returns None if the fault was never detected. Returns ``+inf`` if detected
    and the limit was never crossed.
    """
    if t_detect is None:
        return None
    if t_limit_cross is None:
        return math.inf
    return float(t_limit_cross) - float(t_detect)


@dataclass(frozen=True)
class FarResult:
    """False-alarm-rate estimate."""
    count: int
    duration_h: float
    rate_per_h: float
    upper95_per_h: float


def poisson_upper(n: int, conf: float = 0.95) -> float:
    """Exact one-sided upper confidence bound on a Poisson mean given ``n`` events."""
    if n < 0:
        raise ValueError("n must be >= 0")
    if not (0.0 < conf < 1.0):
        raise ValueError("conf must be in (0, 1)")
    return float(chi2.ppf(conf, 2 * (n + 1)) / 2.0)


def false_alarm_rate(alarm_times: Sequence[float], duration_h: float, conf: float = 0.95) -> FarResult:
    """False alarms per hour over a clean run of ``duration_h`` hours."""
    if duration_h <= 0:
        raise ValueError("duration_h must be > 0")
    n = len(alarm_times)
    return FarResult(n, float(duration_h), n / duration_h, poisson_upper(n, conf) / duration_h)


@dataclass(frozen=True)
class CurvePoint:
    """One point of the delay-vs-FAR curve."""
    h: float
    design_arl0_s: float
    far_per_h: float
    far_upper95_per_h: float
    n_false_alarms: int
    median_delay_s: float
    mean_delay_s: float
    missed_frac: float
    n_faults: int


def _whiten(trace: np.ndarray, warmup: int) -> np.ndarray:
    if warmup < 1 or len(trace) <= warmup:
        raise ValueError("trace length must exceed warmup (>= 1)")
    mu, phi, sigma = Whitener.fit(trace[:warmup])
    x = trace - mu
    z = np.empty(len(x) - warmup)
    z[:] = (x[warmup:] - phi * x[warmup - 1:-1]) / sigma
    return z


def _cusum_alarm_idx(z: np.ndarray, k: float, hs: np.ndarray, start: int = 0) -> list[list[int]]:
    """Two-sided CUSUM vectorised over thresholds, reset to 0 after each alarm."""
    sp = np.zeros_like(hs)
    sn = np.zeros_like(hs)
    alarms: list[list[int]] = [[] for _ in hs]
    for i in range(start, len(z)):
        if not np.isfinite(z[i]):
            continue
        sp = np.maximum(0.0, sp + z[i] - k)
        sn = np.maximum(0.0, sn - z[i] - k)
        hit = (sp > hs) | (sn > hs)
        if hit.any():
            for j in np.flatnonzero(hit):
                alarms[j].append(i)
            sp[hit] = 0.0
            sn[hit] = 0.0
    return alarms


def delay_far_curve(clean_traces: Sequence[np.ndarray], fault_traces: Sequence[tuple[np.ndarray, int]],
                    h_values: Sequence[float], k: float = 0.5, dt_s: float = 1.0, warmup: int = 300,
                    prewhiten: bool = True) -> list[CurvePoint]:
    """Sweep CUSUM ``h``: false alarms/h on clean traces vs. detection delay on fault traces.

    Args:
        clean_traces: residual traces without faults (already decimated, period ``dt_s``).
        fault_traces: ``(trace, onset_index)``; ``onset_index`` >= ``warmup``.
        h_values: thresholds to sweep.
        k: CUSUM reference value (standardised units).
        warmup: samples used to fit the AR(1) whitener per trace (as in the stage).
        prewhiten: if False, traces are assumed already standardised and ``warmup`` is ignored.

    Delay = first alarm at or after onset, minus onset (seconds); alarms before
    onset restart the CUSUM and are ignored. A fault with no alarm by trace end
    counts as missed (not included in delay statistics).
    """
    hs = np.asarray(h_values, dtype=float)
    w = warmup if prewhiten else 0
    fa = np.zeros(len(hs), dtype=int)
    clean_h = 0.0
    for tr in clean_traces:
        z = _whiten(np.asarray(tr, float), w) if prewhiten else np.asarray(tr, float)
        clean_h += len(z) * dt_s / 3600.0
        for j, a in enumerate(_cusum_alarm_idx(z, k, hs)):
            fa[j] += len(a)
    delays: list[list[float]] = [[] for _ in hs]
    missed = np.zeros(len(hs), dtype=int)
    for tr, onset in fault_traces:
        if onset < w:
            raise ValueError("fault onset inside the warm-up window")
        z = _whiten(np.asarray(tr, float), w) if prewhiten else np.asarray(tr, float)
        on = onset - w
        for j, a in enumerate(_cusum_alarm_idx(z, k, hs)):
            after = [i for i in a if i >= on]
            if after:
                delays[j].append((after[0] - on) * dt_s)
            else:
                missed[j] += 1
    out: list[CurvePoint] = []
    nf = len(fault_traces)
    for j, h in enumerate(hs):
        far = false_alarm_rate([0.0] * int(fa[j]), clean_h) if clean_h > 0 else None
        d = np.array(delays[j])
        out.append(CurvePoint(
            h=float(h), design_arl0_s=cusum_arl(k, float(h)) * dt_s,
            far_per_h=far.rate_per_h if far else math.nan,
            far_upper95_per_h=far.upper95_per_h if far else math.nan,
            n_false_alarms=int(fa[j]),
            median_delay_s=float(np.median(d)) if d.size else math.nan,
            mean_delay_s=float(np.mean(d)) if d.size else math.nan,
            missed_frac=float(missed[j] / nf) if nf else math.nan, n_faults=nf))
    return out
