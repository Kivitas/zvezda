"""Bit-exact model of ``rtl/echo_timer.v``, from the raw pin samples of one slot.

Time is counted in clock cycles. ``raw[c]`` is the level of the selected echo pin during
cycle ``c``; ``tick_cycles`` are the cycles in which ``tick_us`` is high; ``start`` is the
tick cycle that opened the slot.
"""
from __future__ import annotations

from bisect import bisect_left
from collections.abc import Sequence

ECHO_VALID, ECHO_NO_ECHO, ECHO_TOO_LONG, ECHO_STUCK_HIGH = 0x01, 0x02, 0x04, 0x08
SYNC_DELAY = 2


def channel_of_slot(slot: int, n: int) -> int:
    """Round-robin schedule: slot 0 (first after reset) is channel 0."""
    return slot % n


def measure(raw: Sequence[int], tick_cycles: Sequence[int], start: int, *, trig_us: int,
            timeout_us: int, filter_len: int) -> tuple[int, int, int]:
    """Return ``(flags, echo_us, event_cycle)`` of the slot that starts at ``start``.

    The result appears on the output in cycle ``event_cycle + 1``.
    """
    first = bisect_left(tick_cycles, start) + 1          # first tick after the start
    open_c = tick_cycles[first + trig_us - 1]            # trigger falls, window opens
    close_c = tick_cycles[first + trig_us + timeout_us - 1]

    # synchroniser + glitch filter (cleared at the slot start)
    filt = {start + 1: 0}
    level = count = 0
    for c in range(start + 1, close_c + 1):
        x = raw[c - SYNC_DELAY] if c >= SYNC_DELAY else 0
        if x == level:
            count = 0
        elif count == filter_len - 1:
            level, count = x, 0
        else:
            count += 1
        filt[c + 1] = level

    if filt[open_c]:
        return ECHO_STUCK_HIGH, 0, open_c
    rise = next((c for c in range(open_c + 1, close_c) if filt[c] and not filt[c - 1]), None)
    if rise is None:
        return ECHO_NO_ECHO, 0, close_c
    fall = next((c for c in range(rise + 1, close_c + 1) if not filt[c]), None)
    if fall is None:
        return ECHO_TOO_LONG, 0, close_c
    width = bisect_left(tick_cycles, fall) - bisect_left(tick_cycles, rise)
    return ECHO_VALID, width, fall
