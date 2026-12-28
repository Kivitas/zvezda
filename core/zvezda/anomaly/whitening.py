"""Online AR(1) prewhitening.

Twin residuals are autocorrelated (slow thermal dynamics, model error that
persists for minutes). Change detectors such as CUSUM assume independent
samples; feeding them correlated data makes the real false-alarm rate far
higher than the design value. We therefore fit an AR(1) model

    x_t - mu = phi * (x_{t-1} - mu) + e_t,      e_t ~ N(0, sigma_e^2)

on a warm-up window and output standardised innovations

    z_t = ((x_t - mu) - phi * (x_{t-1} - mu)) / sigma_e .

Robust fit (``Whitener.fit``):

1. ``mu`` = 20 % trimmed mean of the window (10 % cut at each end); robust scale
   ``s = 1.4826 * MAD``. Not the median: on quantised data (0.0625 degC probe LSB, 1 Hz,
   noise ~1.3 LSB) the median snaps to a quantisation level or half-level and leaves a
   persistent offset of up to ~0.3 sigma_e in every innovation, which a CUSUM integrates into
   false alarms. The trimmed mean averages across levels (bias << 0.05 sigma_e) and still
   ignores up to 10 % glitches at either end.
2. ``phi`` = lag-1 least squares over pairs whose levels are within ``+-4 s``.
3. Innovations ``e``, robust scale ``s_e = 1.4826 * MAD(e)``; pairs with
   ``|e| > 5 s_e`` (glitches) are dropped and ``phi`` is refitted.
   ``phi`` is clipped to ``[-0.99, 0.99]``.
4. ``sigma_e`` = std of the kept ``e`` winsorised at ``+-3 s_e``, divided by
   the normal-consistency factor of 3-sigma winsorisation (efficiency ~95 %
   vs. 37 % for plain MAD, still bounded influence).

After warm-up the model is **frozen** by default, so a slow fault is not
"learnt" and whitened away. Optionally ``adapt_alpha > 0`` adapts only
``sigma_e`` very slowly (EWMA of clipped ``e^2``, gated at ``|z| < 3``);
``mu`` and ``phi`` never adapt. Even gated adaptation inflates ``sigma_e``
under a sustained fault, so keep ``adapt_alpha`` <= 1e-4 (half-life
>= ~2 h at 1 Hz) if you use it at all.
"""
from __future__ import annotations

import math

import numpy as np
from scipy.stats import norm, trim_mean

_MAD_TO_SIGMA = 1.482602218505602
_WINSOR_C = 3.0
_TRIM = 0.1   # fraction cut at each end for the centre estimate


def _winsor_var_factor(c: float) -> float:
    """E[clip(Z, -c, c)^2] for Z ~ N(0, 1)."""
    tail = 2.0 * (1.0 - norm.cdf(c))
    return (1.0 - tail) - 2.0 * c * norm.pdf(c) + c * c * tail


_WINSOR_FACTOR = math.sqrt(_winsor_var_factor(_WINSOR_C))


def _robust_scale(x: np.ndarray) -> float:
    med = float(np.median(x))
    return _MAD_TO_SIGMA * float(np.median(np.abs(x - med)))


class Whitener:
    """Online AR(1) prewhitener for one channel.

    Args:
        warmup: number of samples used to fit ``mu``, ``phi`` and ``sigma_e``.
            No output is produced during warm-up.
        center: subtract the warm-up trimmed mean (absorbs a constant twin bias).
            If False, ``mu`` is fixed at 0.
        adapt_alpha: 0 (default) freezes the model. >0 slowly adapts ``sigma_e``
            only (see module docstring).
        min_sigma: floor on ``sigma_e`` (protects against a constant warm-up).
        sigma_inflation: multiply the fitted ``sigma_e`` by this factor (>= 1). The
            warm-up estimate of ``sigma_e`` has ~0.73/sqrt(warmup) relative error and
            the estimated mean leaves an offset of ~1/sqrt(warmup) innovation sd in
            the output; at high ARL0 both shorten the real in-control ARL a lot
            (a 4 % low sigma roughly halves ARL0 at h ~ 12.6). A small inflation
            (stage default 1.03 at warmup 1800) makes the design conservative.
    """

    def __init__(self, warmup: int = 300, center: bool = True, adapt_alpha: float = 0.0,
                 min_sigma: float = 1e-9, sigma_inflation: float = 1.0) -> None:
        if warmup < 10:
            raise ValueError("warmup must be >= 10 samples")
        self.warmup = int(warmup)
        self.center = bool(center)
        if not (0.0 <= adapt_alpha <= 1.0):
            raise ValueError("adapt_alpha must be in [0, 1]")
        self.adapt_alpha = float(adapt_alpha)
        self.min_sigma = float(min_sigma)
        if sigma_inflation < 1.0:
            raise ValueError("sigma_inflation must be >= 1")
        self.sigma_inflation = float(sigma_inflation)
        self.reset()

    def reset(self) -> None:
        """Forget the fitted model and start a new warm-up."""
        self._buf: list[float] = []
        self._prev: float | None = None
        self.mu = 0.0
        self.phi = 0.0
        self.sigma = 1.0
        self.ready = False

    @staticmethod
    def fit(x: np.ndarray, center: bool = True, min_sigma: float = 1e-9) -> tuple[float, float, float]:
        """Robust AR(1) fit. Returns ``(mu, phi, sigma_e)``."""
        x = np.asarray(x, dtype=float)
        x = x[np.isfinite(x)]
        if x.size < 3:
            raise ValueError("need at least 3 finite samples")
        mu = float(trim_mean(x, _TRIM)) if center else 0.0
        xc = x - mu
        s = _robust_scale(xc)
        if s <= 0.0:
            s = float(np.std(xc)) or min_sigma
        a, b = xc[:-1], xc[1:]
        # pass 1: drop pairs with a level outlier (> 4 robust sd)
        ok = (np.abs(a) <= 4.0 * s) & (np.abs(b) <= 4.0 * s)
        if not ok.any():
            phi = 0.0
            e = b
            sigma = max(float(np.std(e)), min_sigma)
            return mu, phi, sigma
        phi = Whitener._ls_phi(a[ok], b[ok])
        e = b - phi * a
        se = _robust_scale(e)
        if se <= 0.0:
            se = float(np.std(e))
        # pass 2: also drop pairs whose innovation is an outlier (> 5 robust sd), refit
        eo = e
        if se > 0.0:
            ok &= np.abs(e - np.median(e)) <= 5.0 * se
            if not ok.any():
                phi = 0.0
                e = b
                sigma = max(float(np.std(e)), min_sigma)
                return mu, phi, sigma
            phi = Whitener._ls_phi(a[ok], b[ok])
            e = b - phi * a
            eo = e[ok] if ok.sum() >= 3 else e
            se = _robust_scale(eo)
            if se <= 0.0:
                se = float(np.std(eo))
        if se > 0.0:
            ew = np.clip(eo - np.median(eo), -_WINSOR_C * se, _WINSOR_C * se)
            sigma = float(np.sqrt(np.mean(ew * ew))) / _WINSOR_FACTOR
        else:
            sigma = 0.0
        return mu, phi, max(sigma, min_sigma)

    @staticmethod
    def _ls_phi(a: np.ndarray, b: np.ndarray) -> float:
        den = float(np.dot(a, a))
        phi = float(np.dot(a, b) / den) if den > 0 else 0.0
        return min(max(phi, -0.99), 0.99)

    def set_model(self, mu: float, phi: float, sigma: float, prev: float | None = None) -> None:
        """Install a model fitted elsewhere (``sigma`` is multiplied by ``sigma_inflation``)."""
        if not (math.isfinite(mu) and math.isfinite(phi) and math.isfinite(sigma)):
            raise ValueError("mu, phi, and sigma must be finite")
        self.mu = float(mu)
        self.phi = min(max(float(phi), -0.99), 0.99)
        self.sigma = max(float(sigma), self.min_sigma) * self.sigma_inflation
        self.ready = True
        self._buf = []
        self._prev = float(prev) if prev is not None and math.isfinite(prev) else None

    def track_mean(self, x: float, alpha: float) -> None:
        """Move ``mu`` towards ``x`` by ``alpha`` (slow bias tracking; the caller gates it)."""
        self.mu += alpha * (float(x) - self.mu)

    def restart(self) -> None:
        """Forget the previous sample (after a data gap) but keep the fitted model.

        The next innovation is then taken against the stationary distribution,
        ``z = (x - mu) * sqrt(1 - phi^2) / sigma_e`` (same unit variance), instead of
        against a pre-gap sample the AR(1) memory no longer links to.
        """
        self._prev = None

    def update(self, x: float) -> float | None:
        """Feed one sample. Returns the standardised innovation, or None during warm-up
        (or for a non-finite sample)."""
        if not math.isfinite(x):
            return None
        if not self.ready:
            self._buf.append(float(x))
            if len(self._buf) >= self.warmup:
                self.mu, self.phi, self.sigma = self.fit(np.array(self._buf), self.center, self.min_sigma)
                self.sigma *= self.sigma_inflation
                self.ready = True
                self._buf = []
            self._prev = float(x)
            return None
        if self._prev is None:
            e = (x - self.mu) * math.sqrt(max(0.0, 1.0 - self.phi * self.phi))
        else:
            e = (x - self.mu) - self.phi * (self._prev - self.mu)
        self._prev = float(x)
        z = e / self.sigma
        if self.adapt_alpha > 0.0 and abs(z) < 3.0:
            var = (1.0 - self.adapt_alpha) * self.sigma ** 2 + self.adapt_alpha * e * e
            self.sigma = max(math.sqrt(var), self.min_sigma)
        return z

    def whiten_array(self, x: np.ndarray) -> np.ndarray:
        """Convenience: feed a whole array, return innovations (NaN during warm-up)."""
        out = np.full(len(x), np.nan)
        for i, v in enumerate(np.asarray(x, dtype=float)):
            z = self.update(float(v))
            if z is not None:
                out[i] = z
        return out


class PeriodicBaseline:
    """Periodic mean of a residual (e.g. the orbit-periodic twin model error), fitted once.

    An open-loop twin whose parameters are a few % off leaves a residual that repeats
    every orbit (it is driven by the environment), with an amplitude several times the
    sensor noise. That component is deterministic, not noise: it is estimated over a
    warm-up covering one full period and subtracted before whitening.

    Model (least squares over the warm-up window)::

        x(t) = a + sum_{j=1..d} b_j u^j + sum_{k=1..K} c_k cos(k w t) + s_k sin(k w t),
        u = (t - t_end) / period,  w = 2 pi / period

    The polynomial (``drift_order`` d, default 1: linear) absorbs a slow drift inside the window (otherwise one period of a
    drifting residual is indistinguishable from a sawtooth and leaves a step at the wrap
    point); a truncated Fourier series is continuous across the wrap, which is what makes
    the drift identifiable. The baseline used afterwards is ``a + periodic(t)``, i.e. the
    level at the *end* of the window; the drift is not extrapolated (slow level changes
    after warm-up are the whitener's gated mean tracking, see ``mean_track_s``).
    Phase is ``t mod period`` on the aligned timeline (the orbit environment's phase
    reference). ``harmonics`` K sets the resolution (period / 2K, 67 s for 40 harmonics
    of a 90 min orbit).
    """

    def __init__(self, period_s: float, harmonics: int = 40, grid_s: float = 1.0, drift_order: int = 1) -> None:
        if period_s <= 0 or harmonics < 1 or grid_s <= 0 or drift_order < 0:
            raise ValueError("period_s, harmonics and grid_s must be > 0, drift_order >= 0")
        self.drift_order = int(drift_order)
        self.period_s = float(period_s)
        self.harmonics = int(harmonics)
        self.n_grid = max(8, round(self.period_s / grid_s))
        self.grid_s = self.period_s / self.n_grid
        self.values = np.zeros(self.n_grid)
        self.level = 0.0
        self.drift_per_s = 0.0
        self._drift = np.zeros(0)
        self.ready = False

    def _basis(self, t_s: np.ndarray) -> np.ndarray:
        w = 2.0 * math.pi / self.period_s
        k = np.arange(1, self.harmonics + 1)
        ph = np.outer(np.asarray(t_s, dtype=float), k) * w
        return np.hstack([np.cos(ph), np.sin(ph)])

    def fit(self, t_s: np.ndarray, x: np.ndarray) -> None:
        """Fit from samples at times ``t_s`` (seconds); robust to a few glitches (one reweighting pass)."""
        t_s = np.asarray(t_s, dtype=float)
        x = np.asarray(x, dtype=float)
        finite = np.isfinite(t_s) & np.isfinite(x)
        t_s = t_s[finite]
        x = x[finite]
        if t_s.size < 4 * self.harmonics + 4:
            raise ValueError("periodic baseline: too few samples for the number of harmonics")
        t_end = float(t_s.max())
        u = (t_s - t_end) / self.period_s
        nd = 1 + self.drift_order
        A = np.hstack([np.vander(u, nd, increasing=True), self._basis(t_s)])
        keep = np.ones(t_s.size, dtype=bool)
        for _ in range(2):
            if not keep.any():
                break
            coef, *_ = np.linalg.lstsq(A[keep], x[keep], rcond=None)
            r = x - A @ coef
            s = _robust_scale(r[keep]) or float(np.std(r[keep])) or 1.0
            keep = np.abs(r) <= 5.0 * s
        self.level = float(coef[0])
        self._drift = coef[1:nd].copy()
        self.drift_per_s = float(coef[1]) / self.period_s if nd > 1 else 0.0
        grid = np.arange(self.n_grid) * self.grid_s
        self.values = self.level + self._basis(grid) @ coef[nd:]
        self.ready = True

    def drift(self, dt_s: np.ndarray) -> np.ndarray:
        """In-window drift (relative to the end level) at ``dt_s = t - t_end`` (<= 0)."""
        u = np.asarray(dt_s, dtype=float) / self.period_s
        if self.drift_order and self._drift.size:
            return sum(c * u ** (k + 1) for k, c in enumerate(self._drift))
        return 0.0 * u

    def __call__(self, t_s: float) -> float:
        """Baseline at time ``t_s`` (0 before :meth:`fit`)."""
        if not self.ready:
            return 0.0
        u = math.fmod(t_s, self.period_s) / self.grid_s
        if u < 0:
            u += self.n_grid
        i = int(u)
        f = u - i
        return float((1.0 - f) * self.values[i % self.n_grid] + f * self.values[(i + 1) % self.n_grid])
