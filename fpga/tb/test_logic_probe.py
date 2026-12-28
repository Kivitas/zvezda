"""cocotb + pytest tests for rtl/logic_probe.v against golden/probe.py."""
from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden.probe import LogicProbeModel

CLK_PERIOD_NS = 10


async def _reset(dut, cycles: int = 4) -> None:
    dut.rst.value = 1
    dut.probe_in.value = 0
    dut.sample_en.value = 0
    dut.arm_valid.value = 0
    dut.trigger_mask.value = 0
    dut.pre_samples.value = 0
    dut.rd_req.value = 0
    dut.rd_index.value = 0
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def _arm(dut, gld: LogicProbeModel, mask: int, pre: int) -> None:
    await FallingEdge(dut.clk)
    dut.arm_valid.value = 1
    dut.trigger_mask.value = mask
    dut.pre_samples.value = pre
    await RisingEdge(dut.clk)
    gld.arm(mask, pre)
    await FallingEdge(dut.clk)
    dut.arm_valid.value = 0


async def _send_sample(dut, gld: LogicProbeModel, val: int, en: int = 1) -> None:
    await FallingEdge(dut.clk)
    dut.probe_in.value = val
    dut.sample_en.value = en
    await RisingEdge(dut.clk)
    if en:
        gld.sample(val)
    await ReadOnly()
    assert int(dut.armed.value) == int(gld.armed)
    assert int(dut.triggered.value) == int(gld.triggered)
    assert int(dut.done.value) == int(gld.done)
    assert int(dut.sample_count.value) == gld.sample_count
    await FallingEdge(dut.clk)
    dut.sample_en.value = 0


async def _verify_readout(dut, gld: LogicProbeModel, pipelined: bool = True) -> None:
    n = gld.sample_count
    expected = gld.readout()
    assert len(expected) == n

    if pipelined and n > 0:
        # Back-to-back 1-cycle pipelined readout
        got: list[int] = []
        for idx in range(n):
            await FallingEdge(dut.clk)
            dut.rd_req.value = 1
            dut.rd_index.value = idx
            await RisingEdge(dut.clk)
            await ReadOnly()
            assert int(dut.rd_valid.value) == 1
            got.append(int(dut.rd_data.value))
        await FallingEdge(dut.clk)
        dut.rd_req.value = 0
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.rd_valid.value) == 0
        assert got == expected
        await FallingEdge(dut.clk)
    else:
        for idx in range(n):
            await FallingEdge(dut.clk)
            dut.rd_req.value = 1
            dut.rd_index.value = idx
            await RisingEdge(dut.clk)
            await FallingEdge(dut.clk)
            dut.rd_req.value = 0
            await ReadOnly()
            assert int(dut.rd_valid.value) == 1
            assert int(dut.rd_data.value) == expected[idx], (
                f"rd_index={idx}: got {int(dut.rd_data.value):#010x}, expected {expected[idx]:#010x}"
            )
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.rd_valid.value) == 0


@cocotb.test()
async def cocotb_logic_probe(dut) -> None:
    width = int(os.environ["WIDTH"])
    depth = int(os.environ["DEPTH"])
    gld = LogicProbeModel(width=width, depth=depth)

    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)
    await ReadOnly()
    assert int(dut.armed.value) == 0
    assert int(dut.triggered.value) == 0
    assert int(dut.done.value) == 0
    assert int(dut.sample_count.value) == 0
    assert int(dut.rd_valid.value) == 0

    # Samples while disarmed are ignored
    for i in range(5):
        await _send_sample(dut, gld, 0xDEAD0000 | i, en=1)

    # 1. Immediate trigger (mask=0, pre=0), with sample_en=0 gaps & post-done freeze
    await _arm(dut, gld, mask=0, pre=0)
    for i in range(depth + 10):
        if i % 7 == 0:
            await _send_sample(dut, gld, 0xFFFF0000, en=0)
        await _send_sample(dut, gld, 0xA0000000 | i, en=1)
    assert gld.done and gld.sample_count == depth
    await _verify_readout(dut, gld, pipelined=True)

    # 2. Bit trigger with pre_samples and ring wrap-around (> depth pre-trigger samples)
    await _arm(dut, gld, mask=0x0080, pre=40)
    rng = random.Random(123)
    for i in range(depth + 55):
        val = ((rng.randrange(1 << 16) << 16) | (i & 0xFF7F))
        await _send_sample(dut, gld, val, en=1)
    assert not gld.triggered and gld.sample_count == 40
    # Trigger sample
    await _send_sample(dut, gld, 0x12340080, en=1)
    assert gld.triggered
    # Remaining post-trigger samples
    for i in range(depth - 1 - 40):
        await _send_sample(dut, gld, 0x56780000 | i, en=1)
    assert gld.done and gld.sample_count == depth
    # Extra samples must not overwrite frozen ring buffer
    for i in range(8):
        await _send_sample(dut, gld, 0xBAD00000 | i, en=1)
    await _verify_readout(dut, gld, pipelined=True)

    # 3. pre_samples clamping (pre_samples > depth - 1)
    await _arm(dut, gld, mask=0x0001, pre=depth + 100)
    for i in range(depth + 20):
        await _send_sample(dut, gld, (i << 1) & 0xFFFF, en=1)
    assert not gld.triggered and gld.sample_count == depth - 1
    await _send_sample(dut, gld, 0xCAFE0001, en=1)
    assert gld.done and gld.sample_count == depth
    await _verify_readout(dut, gld, pipelined=False)

    # 4. Early trigger (fewer than pre_samples captured before trigger)
    await _arm(dut, gld, mask=0x0004, pre=64)
    for i in range(9):
        await _send_sample(dut, gld, 0x00010000 | (i << 3), en=1)
    await _send_sample(dut, gld, 0x00010004, en=1)  # trigger at sample 9
    for i in range(depth - 1 - 64):
        await _send_sample(dut, gld, 0x00020000 | i, en=1)
    assert gld.done and gld.sample_count == 9 + 1 + (depth - 1 - 64)
    await _verify_readout(dut, gld, pipelined=True)

    # 5. Re-arm mid-capture cancels previous run and restarts cleanly
    await _arm(dut, gld, mask=0x0100, pre=12)
    for i in range(20):
        await _send_sample(dut, gld, i, en=1)
    assert gld.armed and not gld.triggered
    await _arm(dut, gld, mask=0x0002, pre=8)
    for i in range(5):
        await _send_sample(dut, gld, 0x33330000, en=1)
    await _send_sample(dut, gld, 0x44440002, en=1)
    for i in range(depth - 1 - 8):
        await _send_sample(dut, gld, 0x55550000 | i, en=1)
    assert gld.done and gld.sample_count == 5 + 1 + (depth - 1 - 8)
    await _verify_readout(dut, gld, pipelined=True)


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_logic_probe(simulator: str) -> None:
    width, depth = 32, 256
    run_cocotb(
        module_name="test_logic_probe",
        sources=["logic_probe.v"],
        toplevel="logic_probe",
        parameters={"WIDTH": width, "DEPTH": depth},
        simulator=simulator,
        testcase="cocotb_logic_probe",
        extra_env={"WIDTH": str(width), "DEPTH": str(depth)},
    )
