"""Shared valid/ready driver for the DSP testbenches (not a test module)."""
from __future__ import annotations

import random

from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

INT16_EDGES = [-32768, -32767, -16385, -16384, -1, 0, 1, 2, 16383, 16384, 32766, 32767]


def rand_int16(rng: random.Random) -> int:
    r = rng.random()
    if r < 0.25:
        return rng.choice(INT16_EDGES)
    if r < 0.40:
        return rng.randint(-8, 8)
    return rng.randint(-32768, 32767)


async def reset(dut) -> None:
    await FallingEdge(dut.clk)  # leave any ReadOnly phase
    dut.in_valid.value = 0
    dut.in_data.value = 0
    dut.out_ready.value = 0
    dut.rst.value = 1
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def start(dut) -> None:
    Clock(dut.clk, 10, unit="ns").start()
    await reset(dut)


async def stream(dut, samples, read, *, p_valid=1.0, p_ready=1.0, seed=0, max_gap=200):
    """Push ``samples`` through the DUT; return ``(outputs, cycles)``.

    ``read(dut)`` samples the output payload. While ``out_valid && !out_ready`` the payload
    must not change.
    """
    rng = random.Random(seed)
    out: list = []
    i = 0
    cycles = idle = 0
    offering = False
    held = None
    while len(out) < len(samples):
        await FallingEdge(dut.clk)
        # valid, once raised, stays up until the transfer
        offering = i < len(samples) and (offering or rng.random() < p_valid)
        dut.in_valid.value = int(offering)
        dut.in_data.value = samples[i] if offering else rng.randint(-32768, 32767)
        ready = rng.random() < p_ready
        dut.out_ready.value = int(ready)
        await ReadOnly()
        cycles += 1
        idle += 1
        if held is not None:
            assert int(dut.out_valid.value) == 1, "out_valid dropped without out_ready"
            assert read(dut) == held, "output changed while stalled"
            held = None
        if int(dut.out_valid.value):
            if ready:
                out.append(read(dut))
                idle = 0
            else:
                held = read(dut)
        if offering and int(dut.in_ready.value):
            i += 1
            offering = False
        assert idle < max_gap, f"no output for {max_gap} cycles at sample {i}"
    await FallingEdge(dut.clk)
    dut.in_valid.value = 0
    dut.out_ready.value = 1
    # nothing further may appear
    for _ in range(40):
        await FallingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.out_valid.value) == 0, "spurious extra output"
    return out, cycles
