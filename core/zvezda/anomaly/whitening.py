"""Online AR(1) prewhitening.

Twin residuals are autocorrelated (slow thermal dynamics, model error that
persists for minutes). Change detectors such as CUSUM assume independent
samples; feeding them correlated data makes the real false-alarm rate far
higher than the design value. We therefore fit an AR(1) model

    x_t - mu = phi * (x_{t-1} - mu) + e_t,      e_t ~ N(0, sigma_e^2)

on a warm-up window and output standardised innovations

    z_t = ((x_t - mu) - phi * (x_{t-1} - mu)) / sigma_e .

Robust fit (``Whitener.fit``):

1. ``mu`` = median of the window; robust scale ``s = 1.4826 * MAD``.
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
from scipy.stats import norm

_MAD_TO_SIGMA = 1.482602218505602
_WINSOR_C = 3.0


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
        center: subtract the warm-up median (absorbs a constant twin bias).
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
        mu = float(np.median(x)) if center else 0.0
        xc = x - mu
        s = _robust_scale(xc)
        if s <= 0.0:
            s = float(np.std(xc)) or min_sigma
        a, b = xc[:-1], xc[1:]
        # pass 1: drop pairs with a level outlier (> 4 robust sd)
        ok = (np.abs(a) <= 4.0 * s) & (np.abs(b) <= 4.0 * s)
        phi = Whitener._ls_phi(a[ok], b[ok])
        e = b - phi * a
        se = _robust_scale(e)
        if se <= 0.0:
            se = float(np.std(e))
        # pass 2: also drop pairs whose innovation is an outlier (> 5 robust sd), refit
        if se > 0.0:
            ok &= np.abs(e - np.median(e)) <= 5.0 * se
            phi = Whitener._ls_phi(a[ok], b[ok])
            e = b - phi * a
            eo = e[ok] if ok.sum() >= 3 else e
            se = _robust_scale(eo)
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
        prev = self._prev if self._prev is not None else x
        e = (x - self.mu) - self.phi * (prev - self.mu)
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
