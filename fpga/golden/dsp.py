"""Bit-exact integer models of the signal-processing blocks in ``fpga/rtl``.

One object per RTL instance; ``update(x)`` consumes one sample and returns what the module
puts on its output stream. Python ints only.
"""
from __future__ import annotations

# THERMAL payload flag bits (plausibility)
FLAG_VALID, FLAG_RANGE, FLAG_RATE, FLAG_STUCK = 0x01, 0x02, 0x04, 0x08
# CUSUM payload flag bits
CUSUM_ALARM_POS, CUSUM_ALARM_NEG = 0x01, 0x02


def saturate(v: int, width: int = 16) -> int:
    """Clamp ``v`` to the signed ``width``-bit range."""
    hi = (1 << (width - 1)) - 1
    return max(-hi - 1, min(hi, v))


def round_shift_sat(v: int, shift: int, width: int = 16) -> int:
    """``v / 2**shift`` rounded half away from zero, then saturated (``round_sat.v``)."""
    mag = (abs(v) + ((1 << shift) >> 1)) >> shift
    return saturate(-mag if v < 0 else mag, width)


def fixed_mul_q(a: int, b: int, frac: int = 15, width: int = 16) -> int:
    """The contract's fixed-point product: round half away from zero, saturate."""
    return round_shift_sat(a * b, frac, width)


class Median3:
    """``median3.v``: the first sample fills the window."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self._h: tuple[int, int] | None = None

    def update(self, x: int) -> int:
        a, b = self._h if self._h is not None else (x, x)
        self._h = (b, x)
        return sorted((a, b, x))[1]


class Fir:
    """``fir.v``: full-precision sum, one rounding + saturation; first sample fills the line."""

    def __init__(self, coeffs: list[int]) -> None:
        if len(coeffs) < 2 or not all(-32768 <= c <= 32767 for c in coeffs):
            raise ValueError("need >= 2 int16 (Q1.15) coefficients")
        self.coeffs = list(coeffs)
        self.reset()

    def reset(self) -> None:
        self._line: list[int] | None = None

    def update(self, x: int) -> int:
        n = len(self.coeffs)
        self._line = [x] * n if self._line is None else [x, *self._line[:-1]]
        return round_shift_sat(sum(c * s for c, s in zip(self.coeffs, self._line)), 15)

    def packed_coeffs(self) -> str:
        """Verilog literal for the ``COEFFS`` parameter (tap 0 in the low 16 bits)."""
        v = 0
        for k, c in enumerate(self.coeffs):
            v |= (c & 0xFFFF) << (16 * k)
        return f"{16 * len(self.coeffs)}'h{v:0{4 * len(self.coeffs)}x}"


class Ewma:
    """``ewma.v``: state with 15 fraction bits; ``shift`` > 0 means alpha = 2**-shift."""

    def __init__(self, alpha: int = 3277, shift: int = 0, prime: bool = True) -> None:
        self.alpha = 1 << (15 - shift) if shift else alpha
        if not 0 < self.alpha <= 32767:
            raise ValueError("alpha must be Q1.15 in (0, 1)")
        self.prime = prime
        self.reset()

    def reset(self) -> None:
        self.s = 0
        self._primed = False

    def update(self, x: int) -> int:
        if self.prime and not self._primed:
            self.s = x << 15
        else:
            self.s += self.alpha * (x - round_shift_sat(self.s, 15))
        self._primed = True
        return round_shift_sat(self.s, 15)


class Plausibility:
    """``plausibility.v``; returns the THERMAL flags byte of one sample."""

    def __init__(self, lo: int = -12800, hi: int = 19200, max_delta: int = 1280,
                 stuck_n: int = 300) -> None:
        self.lo, self.hi, self.max_delta, self.stuck_n = lo, hi, max_delta, stuck_n
        self.reset()

    def reset(self) -> None:
        self.ref: int | None = None   # previous in-range sample
        self.run = 0                  # identical in-range samples in a row

    def update(self, x: int) -> int:
        if not self.lo <= x <= self.hi:
            return FLAG_RANGE         # changes no state
        flags = 0
        if self.ref is not None and abs(x - self.ref) > self.max_delta:
            flags |= FLAG_RATE
        self.run = min(self.run + 1, 0xFFFF) if self.run and x == self.ref else 1
        self.ref = x
        if self.stuck_n and self.run >= self.stuck_n:
            flags |= FLAG_STUCK
        return flags or FLAG_VALID


class Cusum:
    """``cusum_detector.v``; returns ``(flags, residual, g_pos, g_neg)``."""

    def __init__(self, k: int = 32, h: int = 305, reset_on_alarm: bool = False,
                 g_width: int = 32) -> None:
        self.k, self.h, self.reset_on_alarm = k, h, reset_on_alarm
        self.g_max = (1 << g_width) - 1
        self.reset()

    def reset(self) -> None:
        self.g_pos = 0
        self.g_neg = 0

    def update(self, x: int) -> tuple[int, int, int, int]:
        pos = min(self.g_max, max(0, self.g_pos + x - self.k))
        neg = min(self.g_max, max(0, self.g_neg - x - self.k))
        flags = (CUSUM_ALARM_POS if pos > self.h else 0) | (CUSUM_ALARM_NEG if neg > self.h else 0)
        self.g_pos = 0 if self.reset_on_alarm and flags & CUSUM_ALARM_POS else pos
        self.g_neg = 0 if self.reset_on_alarm and flags & CUSUM_ALARM_NEG else neg
        return flags, x, pos, neg
