"""Change detectors on standardised innovations: two-sided CUSUM and EWMA.

Both are designed from a **target in-control average run length** (ARL0,
mean number of samples between false alarms), not from "n sigma".

CUSUM (Page, 1954)
------------------
    S+_t = max(0, S+_{t-1} + z_t - k),     S-_t = max(0, S-_{t-1} - z_t - k)
alarm when ``S+ > h`` (direction "+") or ``S- > h`` (direction "-").
Reference value ``k = shift / 2`` is optimal (in the Lorden sense) for a step
of ``shift`` sigma.

Siegmund's approximation for a one-sided CUSUM with N(mu, 1) input
(Siegmund 1985; Montgomery, *Intro. to SQC*, eq. 9.x)::

    Delta = mu - k,     b = h + 1.166
    ARL(mu) = (exp(-2 Delta b) + 2 Delta b - 1) / (2 Delta^2)     (Delta != 0)
    ARL(mu) = b^2                                                 (Delta == 0)

Two-sided combination: ``1/ARL_2 = 1/ARL+(mu) + 1/ARL-(mu)`` with
``ARL-(mu) = ARL+(-mu)``. In control (mu = 0) this gives ARL0_2 = ARL0_1 / 2.
``design_cusum`` solves ARL0_2(h) = target for h with Brent's method.
The approximation is within a few percent for k in [0.25, 1] and h >= 2.

EWMA (Roberts, 1959)
--------------------
    w_t = (1 - lam) w_{t-1} + lam z_t,   w_0 = 0
alarm when ``|w_t| > L * sigma_w`` with ``sigma_w = sqrt(lam / (2 - lam))``
(asymptotic limits, default) or the exact
``sqrt(lam/(2-lam) * (1 - (1-lam)^(2t)))`` (``exact_limits=True``, faster
start-up response, slightly more early false alarms).
ARL is computed with the Brook & Evans (1972) Markov-chain method
(``ewma_arl``); ``design_ewma`` solves ARL0(L) = target.

Debounce (both detectors): after an alarm in a direction, no further alarm
in that direction until the statistic falls below ``rearm_frac * threshold``
(default 0.5). The statistic is **not** reset at alarm, so a persistent
fault gives exactly one alarm per direction.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy.optimize import brentq
from scipy.stats import norm

SIEGMUND_B = 1.166


@dataclass(frozen=True)
class Alarm:
    """One detector alarm."""
    direction: str          # "+" | "-"
    stat: float
    threshold: float
    first_t_us: int         # estimated onset
    extra: dict[str, Any] = field(default_factory=dict)


# ---------------------------------------------------------------- CUSUM design
def cusum_arl_one_sided(k: float, h: float, mu: float = 0.0) -> float:
    """Siegmund's ARL approximation for an upper one-sided CUSUM, input N(mu, 1)."""
    delta = mu - k
    b = h + SIEGMUND_B
    if abs(delta) < 1e-12:
        return b * b
    x = -2.0 * delta * b
    if x > 700.0:  # overflow guard; ARL astronomically large
        return math.inf
    return (math.exp(x) - x - 1.0) / (2.0 * delta * delta)


def cusum_arl(k: float, h: float, shift: float = 0.0) -> float:
    """Two-sided CUSUM ARL (Siegmund) for a mean shift of ``shift`` sigma.

    ``shift = 0`` gives ARL0; ``shift != 0`` gives ARL1 (zero-state).
    """
    up = cusum_arl_one_sided(k, h, shift)
    dn = cusum_arl_one_sided(k, h, -shift)
    inv = (0.0 if math.isinf(up) else 1.0 / up) + (0.0 if math.isinf(dn) else 1.0 / dn)
    return math.inf if inv == 0.0 else 1.0 / inv


def design_cusum(arl0_samples: float, shift_sigma: float = 1.0) -> tuple[float, float]:
    """Design a two-sided CUSUM. Returns ``(k, h)``.

    ``k = shift_sigma / 2``; ``h`` solves ``cusum_arl(k, h, 0) == arl0_samples``.
    """
    if shift_sigma <= 0:
        raise ValueError("shift_sigma must be > 0")
    k = shift_sigma / 2.0
    target = math.log(arl0_samples)

    def f(h: float) -> float:
        return math.log(cusum_arl(k, h, 0.0)) - target

    if f(0.0) > 0:
        raise ValueError(f"arl0_samples={arl0_samples} too small for k={k} (h would be < 0)")
    hi = 1.0
    while f(hi) < 0:
        hi *= 2.0
        if hi > 1e4:
            raise ValueError("could not bracket h")
    h = brentq(f, 0.0, hi, xtol=1e-10)
    return k, float(h)


def cusum_arl1(k: float, h: float, shift_sigma: float) -> float:
    """Approximate detection delay (zero-state ARL, samples) for a step of ``shift_sigma``."""
    return cusum_arl(k, h, shift_sigma)


# ---------------------------------------------------------------- EWMA design
def ewma_arl(lam: float, L: float, shift: float = 0.0, n_states: int = 201) -> float:
    """Zero-state ARL of a two-sided EWMA with asymptotic limits (Brook & Evans Markov chain)."""
    if not 0.0 < lam <= 1.0:
        raise ValueError("lam must be in (0, 1]")
    m = int(n_states) | 1
    c = L * math.sqrt(lam / (2.0 - lam))
    w = 2.0 * c / m
    u = -c + w * (np.arange(m) + 0.5)
    base = (1.0 - lam) * u[:, None]
    hi = (u[None, :] + w / 2.0 - base) / lam - shift
    lo = (u[None, :] - w / 2.0 - base) / lam - shift
    p = norm.cdf(hi) - norm.cdf(lo)
    arl = np.linalg.solve(np.eye(m) - p, np.ones(m))
    return float(arl[m // 2])


def design_ewma(arl0_samples: float, lam: float = 0.1) -> float:
    """Return ``L`` such that the two-sided EWMA has in-control ARL ``arl0_samples``."""
    target = math.log(arl0_samples)

    def f(L: float) -> float:
        return math.log(ewma_arl(lam, L)) - target

    return float(brentq(f, 0.5, 7.0, xtol=1e-8))


# ---------------------------------------------------------------- online detectors
class Cusum:
    """Two-sided CUSUM with debounce and onset estimation.

    Onset (``first_t_us``) is the time of the first sample of the current
    positive excursion, i.e. the sample right after the CUSUM's last zero
    (Page's change-point estimate).
    """

    def __init__(self, k: float, h: float, rearm_frac: float = 0.5) -> None:
        self.k = float(k)
        self.h = float(h)
        self.rearm_frac = float(rearm_frac)
        self.reset()

    @classmethod
    def design(cls, arl0_samples: float, shift_sigma: float = 1.0, rearm_frac: float = 0.5) -> Cusum:
        """Build from a target ARL0 (samples) and design shift (sigma)."""
        k, h = design_cusum(arl0_samples, shift_sigma)
        return cls(k, h, rearm_frac)

    def reset(self) -> None:
        """Zero the statistics and re-arm."""
        self.s_pos = 0.0
        self.s_neg = 0.0
        self._onset_pos = 0
        self._onset_neg = 0
        self._armed_pos = True
        self._armed_neg = True

    def update(self, z: float, t_us: int) -> list[Alarm]:
        """Feed one standardised sample taken at ``t_us``; return new alarms (0..2)."""
        if not math.isfinite(z):
            return []
        out: list[Alarm] = []
        if self.s_pos == 0.0:
            self._onset_pos = t_us
        if self.s_neg == 0.0:
            self._onset_neg = t_us
        self.s_pos = max(0.0, self.s_pos + z - self.k)
        self.s_neg = max(0.0, self.s_neg - z - self.k)
        rearm = self.rearm_frac * self.h
        if self._armed_pos and self.s_pos > self.h:
            self._armed_pos = False
            out.append(Alarm("+", self.s_pos, self.h, self._onset_pos, {"k": self.k, "h": self.h}))
        elif not self._armed_pos and self.s_pos < rearm:
            self._armed_pos = True
        if self._armed_neg and self.s_neg > self.h:
            self._armed_neg = False
            out.append(Alarm("-", self.s_neg, self.h, self._onset_neg, {"k": self.k, "h": self.h}))
        elif not self._armed_neg and self.s_neg < rearm:
            self._armed_neg = True
        return out


class Ewma:
    """Two-sided EWMA chart on standardised innovations, with debounce.

    Onset (``first_t_us``) for a "+" alarm is the first sample after the EWMA
    last was <= 0 (mirror for "-").
    """

    def __init__(self, lam: float = 0.1, L: float = 3.0, exact_limits: bool = False,
                 rearm_frac: float = 0.5) -> None:
        if not 0.0 < lam <= 1.0:
            raise ValueError("lam must be in (0, 1]")
        self.lam = float(lam)
        self.L = float(L)
        self.exact_limits = bool(exact_limits)
        self.rearm_frac = float(rearm_frac)
        self.sigma_w = math.sqrt(lam / (2.0 - lam))
        self.reset()

    @classmethod
    def design(cls, arl0_samples: float, lam: float = 0.1, rearm_frac: float = 0.5) -> Ewma:
        """Build from a target ARL0 (samples)."""
        return cls(lam, design_ewma(arl0_samples, lam), rearm_frac=rearm_frac)

    def reset(self) -> None:
        """Zero the statistic and re-arm."""
        self.w = 0.0
        self.n = 0
        self._onset_pos = 0
        self._onset_neg = 0
        self._armed_pos = True
        self._armed_neg = True

    def limit(self) -> float:
        """Current control limit for ``|w|``."""
        if self.exact_limits:
            f = 1.0 - (1.0 - self.lam) ** (2 * max(self.n, 1))
            return self.L * self.sigma_w * math.sqrt(f)
        return self.L * self.sigma_w

    def update(self, z: float, t_us: int) -> list[Alarm]:
        """Feed one standardised sample; return new alarms (0..1)."""
        if not math.isfinite(z):
            return []
        if self.w <= 0.0:
            self._onset_pos = t_us
        if self.w >= 0.0:
            self._onset_neg = t_us
        self.w = (1.0 - self.lam) * self.w + self.lam * z
        self.n += 1
        lim = self.limit()
        out: list[Alarm] = []
        extra = {"lambda": self.lam, "L": self.L}
        if self._armed_pos and self.w > lim:
            self._armed_pos = False
            out.append(Alarm("+", self.w, lim, self._onset_pos, extra))
        elif not self._armed_pos and self.w < self.rearm_frac * lim:
            self._armed_pos = True
        if self._armed_neg and self.w < -lim:
            self._armed_neg = False
            out.append(Alarm("-", -self.w, lim, self._onset_neg, extra))
        elif not self._armed_neg and -self.w < self.rearm_frac * lim:
            self._armed_neg = True
        return out
