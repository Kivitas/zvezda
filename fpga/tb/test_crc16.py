"""cocotb + pytest tests for crc16 against golden.crc16."""
from __future__ import annotations

import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden import crc16 as golden_crc16

CLK_PERIOD_NS = 10


async def _reset(dut, cycles: int = 3) -> None:
    dut.rst.value = 1
    dut.init.value = 0
    dut.data.value = 0
    dut.data_valid.value = 0
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def _check_frame(
    dut,
    payload: bytes,
    init_with_first: bool = False,
    insert_idle_gaps: bool = False,
    rng: random.Random | None = None,
) -> None:
    expected = golden_crc16.INIT

    if not init_with_first:
        await FallingEdge(dut.clk)
        dut.init.value = 1
        dut.data_valid.value = 0
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.crc.value) == golden_crc16.INIT
        await FallingEdge(dut.clk)
        dut.init.value = 0

    for idx, b in enumerate(payload):
        if insert_idle_gaps and rng is not None and not (init_with_first and idx == 0):
            for _ in range(rng.randint(0, 2)):
                await FallingEdge(dut.clk)
                dut.init.value = 0
                dut.data_valid.value = 0
                await RisingEdge(dut.clk)
                await ReadOnly()
                assert int(dut.crc.value) == expected

        await FallingEdge(dut.clk)
        dut.init.value = 1 if (init_with_first and idx == 0) else 0
        dut.data.value = b
        dut.data_valid.value = 1
        await RisingEdge(dut.clk)
        await ReadOnly()
        expected = golden_crc16.step(expected, b)
        assert int(dut.crc.value) == expected, (
            f"byte[{idx}]={b:#04x}: expected {expected:#06x}, got {int(dut.crc.value):#06x}"
        )

    await FallingEdge(dut.clk)
    dut.init.value = 0
    dut.data_valid.value = 0
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.crc.value) == golden_crc16.crc16(payload)


@cocotb.test()
async def cocotb_crc16(dut) -> None:
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)
    await ReadOnly()
    assert int(dut.crc.value) == golden_crc16.crc16(b"") == 0xFFFF

    # Empty frame via init
    await _check_frame(dut, b"", init_with_first=False)

    # Standard CCITT-FALSE check vector: "123456789" -> 0x29B1
    await _check_frame(dut, b"123456789", init_with_first=False)
    assert int(dut.crc.value) == 0x29B1

    # Simultaneous init=1 and data_valid=1 on first byte (back-to-back without idle clear)
    await _check_frame(dut, b"123456789", init_with_first=True)
    assert int(dut.crc.value) == 0x29B1

    # Random lengths with idle gaps and alternating clear methods
    rng = random.Random(2026)
    for idx, length in enumerate([0, 1, 2, 3, 7, 16, 64, 128]):
        data = bytes(rng.randrange(256) for _ in range(length))
        await _check_frame(
            dut,
            data,
            init_with_first=(idx % 2 == 1 and length > 0),
            insert_idle_gaps=True,
            rng=rng,
        )

    # Reset clears mid-frame
    await FallingEdge(dut.clk)
    dut.data.value = 0xAB
    dut.data_valid.value = 1
    await RisingEdge(dut.clk)
    await _reset(dut, cycles=2)
    await ReadOnly()
    assert int(dut.crc.value) == 0xFFFF


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_crc16(simulator: str) -> None:
    run_cocotb(
        module_name="test_crc16",
        sources=["crc16.v"],
        toplevel="crc16",
        simulator=simulator,
        testcase="cocotb_crc16",
    )
