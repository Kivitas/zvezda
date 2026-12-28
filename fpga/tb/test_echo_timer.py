"""cocotb verification for ``rtl/echo_timer.v`` against ``golden.echo``.

Uses small timing parameters and a small clock divider (4 clk per ``tick_us``,
equivalent to a small ``CLK_HZ``) so multi-channel schedules, glitch filtering,
and timeout boundaries simulate quickly on both Icarus Verilog and Verilator.
"""
from __future__ import annotations

from bisect import bisect_left

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden.echo import (
    ECHO_NO_ECHO,
    ECHO_STUCK_HIGH,
    ECHO_TOO_LONG,
    ECHO_VALID,
    SYNC_DELAY,
    channel_of_slot,
    measure,
)

N_CH = 4
TRIG_US = 6
TIMEOUT_US = 24
SLOT_US = 36
FILTER = 3
CLKS_PER_US = 4


def _set_pulse(raw: list[int], start_c: int, width_c: int, max_c: int) -> None:
    for c in range(max(0, start_c), min(max_c, start_c + width_c)):
        raw[c] = 1


def _build_slot_waveforms(
    total_cycles: int,
    tick_cycles: list[int],
    slot_starts: list[int],
) -> tuple[list[list[int]], dict[int, tuple[int, int, int]]]:
    """Build per-channel raw echo pins covering valid, timeout, stuck, long, and edge cases.

    Also injects fake crosstalk pulses on inactive channels during every slot.
    """
    pins = [[0] * total_cycles for _ in range(N_CH)]
    slot_specs: dict[int, tuple[int, int, int]] = {}

    def slot_bounds(slot_idx: int) -> tuple[int, int, int]:
        start = slot_starts[slot_idx]
        first = bisect_left(tick_cycles, start) + 1
        open_c = tick_cycles[first + TRIG_US - 1]
        close_c = tick_cycles[first + TRIG_US + TIMEOUT_US - 1]
        return start, open_c, close_c

    def drive_for_filt(ch: int, rise_filt_c: int, fall_filt_c: int) -> None:
        # filt updates to 1 at cycle rise_filt_c when raw[rise_filt_c - SYNC_DELAY - FILTER] == 1
        d_start = rise_filt_c - SYNC_DELAY - FILTER
        d_end = fall_filt_c - SYNC_DELAY - FILTER
        _set_pulse(pins[ch], d_start, d_end - d_start, total_cycles)

    def add_crosstalk(active_ch: int, start: int, close_c: int) -> None:
        for other in range(N_CH):
            if other != active_ch:
                _set_pulse(pins[other], start + 2, close_c - start, total_cycles)

    # Slot 0 (ch 0): valid echo, medium width
    start, open_c, close_c = slot_bounds(0)
    drive_for_filt(0, open_c + 12, open_c + 12 + 7 * CLKS_PER_US)
    add_crosstalk(0, start, close_c)

    # Slot 1 (ch 1): no echo (also includes a glitch of FILTER-1 cycles that must be rejected)
    start, open_c, close_c = slot_bounds(1)
    _set_pulse(pins[1], open_c + 10, FILTER - 1, total_cycles)
    add_crosstalk(1, start, close_c)

    # Slot 2 (ch 2): stuck high (already high when trigger ends at open_c)
    start, open_c, close_c = slot_bounds(2)
    drive_for_filt(2, open_c, open_c + 40)
    add_crosstalk(2, start, close_c)

    # Slot 3 (ch 3): echo too long (rises in window, stays high past close_c)
    start, open_c, close_c = slot_bounds(3)
    drive_for_filt(3, open_c + 16, close_c + 8)
    add_crosstalk(3, start, close_c)

    # Slot 4 (ch 0): min-range edge case — rises at open_c + 1, falls after exactly FILTER cycles
    start, open_c, close_c = slot_bounds(4)
    drive_for_filt(0, open_c + 1, open_c + 1 + FILTER)
    add_crosstalk(0, start, close_c)

    # Slot 5 (ch 1): valid echo falling right at close_c boundary
    start, open_c, close_c = slot_bounds(5)
    drive_for_filt(1, open_c + 20, close_c)
    add_crosstalk(1, start, close_c)

    # Slot 6 (ch 2): echo rising right at close_c - 1 and staying high at close_c -> TOO_LONG
    start, open_c, close_c = slot_bounds(6)
    drive_for_filt(2, close_c - 1, close_c + 4)
    add_crosstalk(2, start, close_c)

    # Slot 7 (ch 3): echo rising right at close_c -> NO_ECHO (window closes before rise)
    start, open_c, close_c = slot_bounds(7)
    drive_for_filt(3, close_c, close_c + 10)
    add_crosstalk(3, start, close_c)

    # Slot 8 (ch 0): valid echo of width 10 us, tested under out_ready=0 backpressure
    start, open_c, close_c = slot_bounds(8)
    drive_for_filt(0, open_c + 8, open_c + 8 + 10 * CLKS_PER_US)
    add_crosstalk(0, start, close_c)

    # Slot 9 (ch 1): valid echo of width 5 us, emitted while slot 8 result is held (!out_ready)
    start, open_c, close_c = slot_bounds(9)
    drive_for_filt(1, open_c + 8, open_c + 8 + 5 * CLKS_PER_US)
    add_crosstalk(1, start, close_c)

    # Slot 10 (ch 2): valid echo of width 3 us, with enable dropped mid-slot (finishes, stops after)
    start, open_c, close_c = slot_bounds(10)
    drive_for_filt(2, open_c + 8, open_c + 8 + 3 * CLKS_PER_US)
    add_crosstalk(2, start, close_c)

    for s_idx, s_start in enumerate(slot_starts):
        ch = channel_of_slot(s_idx, N_CH)
        slot_specs[s_idx] = measure(
            pins[ch],
            tick_cycles,
            s_start,
            trig_us=TRIG_US,
            timeout_us=TIMEOUT_US,
            filter_len=FILTER,
        )

    return pins, slot_specs


@cocotb.test()
async def cocotb_echo_timer(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    # Reset
    dut.rst.value = 1
    dut.tick_us.value = 0
    dut.enable.value = 0
    dut.echo.value = 0
    dut.out_ready.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    n_slots = 11
    # Start first tick at cycle 2, then every CLKS_PER_US cycles
    first_tick = 2
    tick_cycles = [first_tick + k * CLKS_PER_US for k in range((n_slots + 2) * SLOT_US)]
    tick_set = set(tick_cycles)
    slot_starts = [tick_cycles[s * SLOT_US] for s in range(n_slots)]
    total_cycles = tick_cycles[(n_slots + 1) * SLOT_US] + 20

    pins, golden = _build_slot_waveforms(total_cycles, tick_cycles, slot_starts)

    # Sanity-check our constructed scenarios cover all 4 flag types
    assert golden[0][0] == ECHO_VALID and golden[0][1] == 7
    assert golden[1][0] == ECHO_NO_ECHO and golden[1][1] == 0
    assert golden[2][0] == ECHO_STUCK_HIGH and golden[2][1] == 0
    assert golden[3][0] == ECHO_TOO_LONG and golden[3][1] == 0
    assert golden[4][0] == ECHO_VALID
    assert golden[5][0] == ECHO_VALID
    assert golden[6][0] == ECHO_TOO_LONG and golden[6][1] == 0
    assert golden[7][0] == ECHO_NO_ECHO and golden[7][1] == 0
    assert golden[8][0] == ECHO_VALID and golden[8][1] == 10
    assert golden[9][0] == ECHO_VALID and golden[9][1] == 5
    assert golden[10][0] == ECHO_VALID and golden[10][1] == 3

    # Map expected output appearance cycle (event_cycle + 1) -> (ch, flags, echo_us)
    expected_by_cycle: dict[int, tuple[int, int, int]] = {}
    for s_idx, (flags, width, ev_c) in golden.items():
        if s_idx == 9:
            # Emitted while slot 8's result is held with out_ready=0 -> must be dropped
            continue
        expected_by_cycle[ev_c + 1] = (channel_of_slot(s_idx, N_CH), flags, width)

    slot8_out_c = golden[8][2] + 1
    slot9_out_c = golden[9][2] + 1
    # Release backpressure a few cycles after slot 9's emit would have happened
    hold_start_c = slot8_out_c
    hold_end_c = slot9_out_c + 8

    # Drop enable mid-way through slot 10 (after slot 10 starts, before slot 11 would start)
    disable_c = slot_starts[10] + 10

    seen_results: list[tuple[int, int, int, int]] = []
    trig_ticks_per_slot = [0] * n_slots

    for c in range(total_cycles):
        tick = 1 if c in tick_set else 0
        echo_word = 0
        for ch in range(N_CH):
            if pins[ch][c]:
                echo_word |= 1 << ch
        out_ready = 0 if hold_start_c <= c < hold_end_c else 1
        enable = 1 if c < disable_c else 0

        dut.tick_us.value = tick
        dut.enable.value = enable
        dut.echo.value = echo_word
        dut.out_ready.value = out_ready
        await ReadOnly()

        # Check trigger mutual exclusion and exact channel routing on every cycle
        trig_val = int(dut.trig.value)
        assert (trig_val & (trig_val - 1)) == 0, f"cycle {c}: multiple triggers high: {trig_val:#b}"
        if c > slot_starts[-1] + SLOT_US + 1:
            assert trig_val == 0, f"cycle {c}: trigger started after enable=0: {trig_val:#b}"
        if trig_val != 0:
            active_slot = None
            for s_idx, s_start in enumerate(slot_starts):
                if s_start < c <= (slot_starts[s_idx + 1] if s_idx + 1 < n_slots else s_start + SLOT_US * CLKS_PER_US):
                    active_slot = s_idx
                    break
            assert active_slot is not None, f"cycle {c}: unexpected trigger {trig_val:#b}"
            exp_ch = channel_of_slot(active_slot, N_CH)
            assert trig_val == (1 << exp_ch), (
                f"cycle {c} slot {active_slot}: trig={trig_val:#b} != {1 << exp_ch:#b}"
            )
            if tick:
                trig_ticks_per_slot[active_slot] += 1

        out_valid = int(dut.out_valid.value)
        out_ch = int(dut.out_channel.value)
        out_flags = int(dut.out_flags.value)
        out_us = int(dut.out_echo_us.value)

        if out_valid:
            assert (out_us == 0) or (out_flags == ECHO_VALID), (
                f"cycle {c}: non-zero echo_us={out_us} for flags={out_flags:#x}"
            )

        if hold_start_c <= c < hold_end_c:
            assert out_valid == 1, f"cycle {c}: slot 8 result not held during !out_ready"
            assert (out_ch, out_flags, out_us) == (0, ECHO_VALID, 10), (
                f"cycle {c}: held result corrupted: {(out_ch, out_flags, out_us)}"
            )
        elif out_valid:
            assert out_ready == 1
            seen_results.append((c, out_ch, out_flags, out_us))

        if c in expected_by_cycle and c != slot8_out_c:
            assert out_valid == 1, f"cycle {c}: expected result {expected_by_cycle[c]} missing"
            assert (out_ch, out_flags, out_us) == expected_by_cycle[c], (
                f"cycle {c}: got {(out_ch, out_flags, out_us)} != golden {expected_by_cycle[c]}"
            )

        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)

    # Check trigger duration (TRIG_US ticks per slot, counting ticks while trig is high:
    # trig rises after slot_start tick and falls after open_ev tick -> TRIG_US ticks)
    for s_idx, cnt in enumerate(trig_ticks_per_slot):
        assert cnt == TRIG_US, f"slot {s_idx}: trig was high for {cnt} ticks, expected {TRIG_US}"

    # Slot 8 transfers on cycle hold_end_c (when out_ready returns to 1); slot 9 was dropped
    got_seq = [(ch, flags, us) for _, ch, flags, us in seen_results]
    exp_seq = [
        (channel_of_slot(s, N_CH), golden[s][0], golden[s][1])
        for s in range(n_slots)
        if s != 9
    ]
    assert got_seq == exp_seq, f"result sequence mismatch:\ngot: {got_seq}\nexp: {exp_seq}"


@pytest.mark.parametrize("sim", ["icarus", "verilator"])
def test_echo_timer(sim: str) -> None:
    params = {
        "N": N_CH,
        "TRIG_US": TRIG_US,
        "TIMEOUT_US": TIMEOUT_US,
        "SLOT_US": SLOT_US,
        "FILTER": FILTER,
    }
    run_cocotb(
        "test_echo_timer",
        ["echo_timer.v", "sync2.v"],
        "echo_timer",
        parameters=params,
        simulator=sim,
        testcase="cocotb_echo_timer",
    )
