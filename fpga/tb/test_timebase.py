"""cocotb + pytest tests for timestamp_unit and sync_pulse against golden.timebase."""
from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden import timebase as golden_timebase

CLK_PERIOD_NS = 10


# ---------------------------------------------------------------------------
# timestamp_unit
# ---------------------------------------------------------------------------
@cocotb.test()
async def cocotb_timestamp_unit(dut) -> None:
    clk_hz = int(os.environ["CLK_HZ"])
    dut.rst.value = 1
    dut.load.value = 0
    dut.load_value.value = 0

    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    # Verify post-reset state before first active edge
    await ReadOnly()
    assert int(dut.now_us.value) == 0
    assert int(dut.tick_us.value) == 0

    # Run 15 microseconds and compare every clock edge against golden.timebase.tick_cycle
    target_us = 15
    total_cycles = golden_timebase.tick_cycle(target_us, clk_hz) + 2
    next_k = 1
    next_tick_cyc = golden_timebase.tick_cycle(next_k, clk_hz)

    for cyc in range(1, total_cycles + 1):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if cyc == next_tick_cyc:
            assert int(dut.tick_us.value) == 1, f"clk_hz={clk_hz} cyc={cyc}: expected tick_us=1"
            assert int(dut.now_us.value) == next_k
            next_k += 1
            next_tick_cyc = golden_timebase.tick_cycle(next_k, clk_hz)
        else:
            assert int(dut.tick_us.value) == 0, f"clk_hz={clk_hz} cyc={cyc}: expected tick_us=0"
            assert int(dut.now_us.value) == next_k - 1

    # Load mid-stream and verify phase accumulator + counter restart cleanly
    preset = 0x123456789ABC
    await FallingEdge(dut.clk)
    dut.load.value = 1
    dut.load_value.value = preset
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.now_us.value) == preset
    assert int(dut.tick_us.value) == 0

    await FallingEdge(dut.clk)
    dut.load.value = 0

    next_k = 1
    next_tick_cyc = golden_timebase.tick_cycle(next_k, clk_hz)
    for cyc in range(1, golden_timebase.tick_cycle(8, clk_hz) + 1):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if cyc == next_tick_cyc:
            assert int(dut.tick_us.value) == 1
            assert int(dut.now_us.value) == preset + next_k
            next_k += 1
            next_tick_cyc = golden_timebase.tick_cycle(next_k, clk_hz)
        else:
            assert int(dut.tick_us.value) == 0
            assert int(dut.now_us.value) == preset + next_k - 1

    # Verify 48-bit counter wraparound
    wrap_preset = (1 << 48) - 3
    await FallingEdge(dut.clk)
    dut.load.value = 1
    dut.load_value.value = wrap_preset
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.now_us.value) == wrap_preset
    await FallingEdge(dut.clk)
    dut.load.value = 0

    next_k = 1
    next_tick_cyc = golden_timebase.tick_cycle(next_k, clk_hz)
    for cyc in range(1, golden_timebase.tick_cycle(5, clk_hz) + 1):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if cyc == next_tick_cyc:
            assert int(dut.tick_us.value) == 1
            assert int(dut.now_us.value) == ((wrap_preset + next_k) & ((1 << 48) - 1))
            next_k += 1
            next_tick_cyc = golden_timebase.tick_cycle(next_k, clk_hz)
        else:
            assert int(dut.tick_us.value) == 0


# ---------------------------------------------------------------------------
# sync_pulse
# ---------------------------------------------------------------------------
@cocotb.test()
async def cocotb_sync_pulse(dut) -> None:
    period_us = int(os.environ["PERIOD_US"])
    width_us = int(os.environ["WIDTH_US"])

    dut.rst.value = 1
    dut.tick_us.value = 0
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    await ReadOnly()
    assert int(dut.pulse.value) == 0

    rng = random.Random(55)
    ticks = 0
    target_ticks = 3 * period_us + width_us + 2

    while ticks < target_ticks:
        # Insert 0..3 idle cycles (tick_us=0) and verify pulse stays constant
        idle = 0 if ticks < period_us + width_us else rng.randint(0, 3)
        for _ in range(idle):
            await FallingEdge(dut.clk)
            dut.tick_us.value = 0
            await RisingEdge(dut.clk)
            await ReadOnly()
            assert int(dut.pulse.value) == golden_timebase.sync_level(ticks, period_us, width_us)

        await FallingEdge(dut.clk)
        dut.tick_us.value = 1
        await RisingEdge(dut.clk)
        await ReadOnly()
        ticks += 1
        expected = golden_timebase.sync_level(ticks, period_us, width_us)
        assert int(dut.pulse.value) == expected, (
            f"tick {ticks}: expected pulse={expected}, got {int(dut.pulse.value)}"
        )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
@pytest.mark.parametrize("clk_hz", [1_000_000, 2_000_000, 1_500_000])
def test_timestamp_unit(simulator: str, clk_hz: int) -> None:
    run_cocotb(
        module_name="test_timebase",
        sources=["timestamp_unit.v"],
        toplevel="timestamp_unit",
        parameters={"CLK_HZ": clk_hz},
        simulator=simulator,
        testcase="cocotb_timestamp_unit",
        extra_env={"CLK_HZ": str(clk_hz)},
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_sync_pulse(simulator: str) -> None:
    period_us, width_us = 20, 5
    run_cocotb(
        module_name="test_timebase",
        sources=["sync_pulse.v"],
        toplevel="sync_pulse",
        parameters={"PERIOD_US": period_us, "WIDTH_US": width_us},
        simulator=simulator,
        testcase="cocotb_sync_pulse",
        extra_env={"PERIOD_US": str(period_us), "WIDTH_US": str(width_us)},
    )
