"""Ground timeline: monotonic microseconds since start, optionally sped up (virtual rig only)."""
from __future__ import annotations

import time

#: The timeline starts here (not at 0) so that samples taken just before start stay positive.
T_ORIGIN_US = 1_000_000


class GroundClock:
    """``now_us()`` advances ``speed`` x real time. Use ``speed=1`` with real hardware."""

    def __init__(self, speed: float = 1.0) -> None:
        if not speed > 0:
            raise ValueError("speed must be > 0")
        self.speed = float(speed)
        self._t0_ns = time.monotonic_ns()

    def now_us(self) -> int:
        return T_ORIGIN_US + int((time.monotonic_ns() - self._t0_ns) * self.speed / 1000)

    def wall_s(self, sim_s: float) -> float:
        """Wall-clock duration of ``sim_s`` seconds on this timeline."""
        return sim_s / self.speed
