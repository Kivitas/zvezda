"""Plausibility checks on raw sensor readings (plan section 7, layer 1; PUS S12-like).

These are cheap, model-free checks that run before (and independently of)
the twin. Each check is a small stateful object with ``check(t_us, value)``
returning a list of :class:`PlausAlarm`.

* ``RangeCheck``   value outside ``[lo, hi]`` (sensor/physics range, *not* the
  operational red limit, which belongs to FDIR). Re-arms when back in range.
* ``RateCheck``    ``|dv/dt| > max_rate_per_s`` between consecutive samples.
  Re-arms when the rate is back below ``max_rate_per_s / 2``.
* ``StuckCheck``   variance over the last ``window_s`` seconds below ``eps``
  (needs the window to be fully covered and >= ``min_samples``). Re-arms when
  the variance rises above ``eps`` again.
* ``SeqGapCheck``  per ``source_id``: ``seq > last + 1`` means
  ``seq - last - 1`` packets were lost. ``seq <= last`` is a restart or
  duplicate: tracked, not alarmed.

``stat``/``threshold``/``direction`` conventions (Event.data):

=========== ================= ===================== =========
code        stat              threshold             direction
=========== ================= ===================== =========
PLAUS_RANGE value             violated bound        "+" above hi, "-" below lo
PLAUS_RATE  rate (unit/s)     max_rate_per_s        sign of the rate
PLAUS_STUCK window variance   eps                   "-" (variance too low)
PLAUS_SEQ_GAP missing packets max_gap (0)           "+"
=========== ================= ===================== =========
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass(frozen=True)
class PlausAlarm:
    """One plausibility alarm."""
    code: str
    direction: str
    stat: float
    threshold: float
    first_t_us: int
    extra: dict[str, Any] = field(default_factory=dict)


@dataclass
class PlausibilityConfig:
    """Per-channel plausibility settings. ``None`` disables that check."""
    enabled: bool = True
    lo: float | None = None
    hi: float | None = None
    max_rate_per_s: float | None = None
    stuck_window_s: float | None = 120.0
    stuck_eps: float = 1e-10
    stuck_min_samples: int = 20


#: Defaults, looked up by exact channel, then subsystem prefix, then "*".
#: Thermal: DS18B20/thermistor-class physical range; 5 degC/s is far beyond what
#: any rig node can do (smallest node C ~ 5 J/K at < 10 W -> < 2 degC/s), so a
#: faster change is a sensor glitch. Stuck: exactly constant (var < 1e-10 degC^2)
#: for 120 s; real sensors at 10 Hz always show LSB noise.
#: Power: loads switch in steps, so no rate check; INA226-class range.
DEFAULT_PLAUSIBILITY: dict[str, PlausibilityConfig] = {
    "thermal": PlausibilityConfig(lo=-55.0, hi=125.0, max_rate_per_s=5.0,
                                  stuck_window_s=120.0, stuck_eps=1e-10),
    "power": PlausibilityConfig(lo=-1.0, hi=100.0, max_rate_per_s=None,
                                stuck_window_s=120.0, stuck_eps=1e-12),
    "*": PlausibilityConfig(),
}


class RangeCheck:
    """Static range check with re-arm on return to range."""

    def __init__(self, lo: float | None, hi: float | None) -> None:
        self.lo, self.hi = lo, hi
        self.reset()

    def reset(self) -> None:
        """Re-arm."""
        self._armed = True

    def check(self, t_us: int, v: float) -> list[PlausAlarm]:
        """Check one sample."""
        if not math.isfinite(v):
            if self._armed:
                self._armed = False
                return [PlausAlarm("PLAUS_RANGE", "+", 0.0, 0.0, t_us, {"nonfinite": True})]
            return []
        above = self.hi is not None and v > self.hi
        below = self.lo is not None and v < self.lo
        if not (above or below):
            self._armed = True
            return []
        if not self._armed:
            return []
        self._armed = False
        if above:
            return [PlausAlarm("PLAUS_RANGE", "+", v, float(self.hi), t_us)]  # type: ignore[arg-type]
        return [PlausAlarm("PLAUS_RANGE", "-", v, float(self.lo), t_us)]  # type: ignore[arg-type]


class RateCheck:
    """Rate-of-change check between consecutive samples."""

    def __init__(self, max_rate_per_s: float) -> None:
        self.max_rate = float(max_rate_per_s)
        self.reset()

    def reset(self) -> None:
        """Forget the previous sample and re-arm."""
        self._prev: tuple[int, float] | None = None
        self._armed = True

    def check(self, t_us: int, v: float) -> list[PlausAlarm]:
        """Check one sample."""
        if not math.isfinite(v):
            return []
        prev = self._prev
        if prev is not None and t_us <= prev[0]:
            return []
        self._prev = (t_us, v)
        if prev is None:
            return []
        rate = (v - prev[1]) / ((t_us - prev[0]) * 1e-6)
        if abs(rate) > self.max_rate:
            if self._armed:
                self._armed = False
                return [PlausAlarm("PLAUS_RATE", "+" if rate > 0 else "-", rate, self.max_rate, prev[0])]
        elif abs(rate) < 0.5 * self.max_rate:
            self._armed = True
        return []


class StuckCheck:
    """Stuck-value check: variance over a time window below ``eps``."""

    def __init__(self, window_s: float, eps: float, min_samples: int = 20) -> None:
        self.window_us = int(window_s * 1e6)
        self.eps = float(eps)
        self.min_samples = int(min_samples)
        self.reset()

    def reset(self) -> None:
        """Clear the window and re-arm."""
        self._buf: deque[tuple[int, float]] = deque()
        self._n = 0          # index of the next sample
        self._first = 0      # index of buf[0]
        self._dmin: deque[tuple[int, float]] = deque()  # monotone deques for window min / max
        self._dmax: deque[tuple[int, float]] = deque()
        self._armed = True

    def check(self, t_us: int, v: float) -> list[PlausAlarm]:
        """Check one sample."""
        if not math.isfinite(v):
            return []
        buf = self._buf
        i = self._n
        self._n += 1
        buf.append((t_us, v))
        while self._dmin and self._dmin[-1][1] >= v:
            self._dmin.pop()
        self._dmin.append((i, v))
        while self._dmax and self._dmax[-1][1] <= v:
            self._dmax.pop()
        self._dmax.append((i, v))
        # keep one sample at or before the window start so that coverage can be tested
        while len(buf) > 1 and buf[1][0] <= t_us - self.window_us:
            buf.popleft()
            self._first += 1
        while self._dmin[0][0] < self._first:
            self._dmin.popleft()
        while self._dmax[0][0] < self._first:
            self._dmax.popleft()
        if buf[0][0] > t_us - self.window_us or len(buf) < self.min_samples:
            return []
        # var >= range^2 / (2 n): a wide range proves "not stuck" without computing the variance
        rng = self._dmax[0][1] - self._dmin[0][1]
        if rng * rng >= 2.0 * len(buf) * self.eps:
            var = math.inf
        else:
            vals = np.fromiter((x for _, x in buf), dtype=float, count=len(buf))
            var = float(np.var(vals))
        if var < self.eps:
            if self._armed:
                self._armed = False
                return [PlausAlarm("PLAUS_STUCK", "-", var, self.eps, buf[0][0],
                                   {"window_s": self.window_us / 1e6, "value": v})]
        else:
            self._armed = True
        return []


class SeqGapCheck:
    """Sequence-gap check keyed by ``source_id``."""

    def __init__(self, max_gap: int = 0) -> None:
        self.max_gap = int(max_gap)
        self.reset()

    def reset(self) -> None:
        """Forget all sources."""
        self._last: dict[str, tuple[int, int]] = {}
        self.restarts: dict[str, int] = {}

    def check(self, source_id: str, seq: int, t_us: int) -> list[PlausAlarm]:
        """Check one envelope's sequence counter."""
        last = self._last.get(source_id)
        self._last[source_id] = (seq, t_us)
        if last is None:
            return []
        if seq <= last[0]:
            self.restarts[source_id] = self.restarts.get(source_id, 0) + 1
            return []
        missing = seq - last[0] - 1
        if missing > self.max_gap:
            return [PlausAlarm("PLAUS_SEQ_GAP", "+", float(missing), float(self.max_gap), last[1],
                               {"source_id": source_id, "last_seq": last[0], "seq": seq})]
        return []
