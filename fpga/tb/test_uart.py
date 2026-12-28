"""cocotb + pytest tests for sync2, uart_tx, uart_rx and TX->RX loopback."""
from __future__ import annotations

import os
import random
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge, Timer

from common import run_cocotb
from golden import uart as golden_uart

CLK_PERIOD_NS = 10


async def _reset(dut, cycles: int = 3) -> None:
    dut.rst.value = 1
    for _ in range(cycles):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


# ---------------------------------------------------------------------------
# sync2
# ---------------------------------------------------------------------------
@cocotb.test()
async def cocotb_sync2(dut) -> None:
    rst_val = int(os.environ["RST_VAL"], 0)
    width = int(os.environ["WIDTH"])
    mask = (1 << width) - 1

    dut.d.value = rst_val
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)
    await ReadOnly()
    assert int(dut.q.value) == rst_val

    # Verify exact 2-FF latency on multi-bit transitions
    vectors = [0, mask, (0x55 & mask), (0xAA & mask), rst_val]
    if width == 1:
        vectors = [0, 1, 0, 1]

    prev = rst_val
    for val in vectors:
        await FallingEdge(dut.clk)
        dut.d.value = val
        # Edge 1: meta captures val, q still holds prev
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.q.value) == prev, f"expected 1st-cycle hold {prev:#x}, got {int(dut.q.value):#x}"
        # Edge 2: sync captures meta -> q becomes val
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.q.value) == val, f"expected 2nd-cycle update {val:#x}, got {int(dut.q.value):#x}"
        prev = val

    # Single-cycle pulse transfer (2 cycles later, 1 cycle wide)
    await FallingEdge(dut.clk)
    dut.d.value = rst_val ^ mask
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.d.value = rst_val
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.q.value) == (rst_val ^ mask)
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(dut.q.value) == rst_val

    # Sub-cycle async glitch between clock edges is not captured
    await FallingEdge(dut.clk)
    dut.d.value = rst_val ^ mask
    await Timer(1, unit="ns")
    dut.d.value = rst_val
    for _ in range(4):
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.q.value) == rst_val


# ---------------------------------------------------------------------------
# uart_tx
# ---------------------------------------------------------------------------
@cocotb.test()
async def cocotb_uart_tx(dut) -> None:
    clk_hz = int(os.environ["CLK_HZ"])
    baud = int(os.environ["BAUD"])
    div = golden_uart.divisor(clk_hz, baud)

    dut.s_data.value = 0
    dut.s_valid.value = 0
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)
    await ReadOnly()
    assert int(dut.tx.value) == 1
    assert int(dut.s_ready.value) == 1

    rng = random.Random(42)
    test_bytes = [0x00, 0xFF, 0x55, 0xAA] + [rng.randrange(256) for _ in range(8)]

    async def check_frame(expected_byte: int) -> None:
        bits = golden_uart.frame_bits(expected_byte)
        for bit_idx, expected_bit in enumerate(bits):
            for cyc in range(div):
                if bit_idx == 0 and cyc == 0:
                    # Handshake edge already ran; sample start bit cycle 0 at ReadOnly
                    await ReadOnly()
                else:
                    await RisingEdge(dut.clk)
                    await ReadOnly()
                assert int(dut.tx.value) == expected_bit, (
                    f"byte {expected_byte:#04x} bit {bit_idx} cyc {cyc}: "
                    f"expected {expected_bit}, got {int(dut.tx.value)}"
                )
                assert int(dut.s_ready.value) == 0
                if bit_idx == 0 and cyc == 0:
                    await FallingEdge(dut.clk)
                    dut.s_valid.value = 0

    # Individual bytes with idle gap, then back-to-back bytes
    for idx, b in enumerate(test_bytes):
        back_to_back = idx >= 4
        if not back_to_back:
            await FallingEdge(dut.clk)
            await FallingEdge(dut.clk)
        else:
            # Wait until s_ready is asserted, then present immediately
            while True:
                await FallingEdge(dut.clk)
                if int(dut.s_ready.value) == 1:
                    break
        dut.s_data.value = b
        dut.s_valid.value = 1
        await RisingEdge(dut.clk)  # Handshake edge: start bit loaded
        await check_frame(b)
        # After 10*div cycles from handshake, s_ready returns high on the next edge
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert int(dut.s_ready.value) == 1
        assert int(dut.tx.value) == 1


# ---------------------------------------------------------------------------
# uart_rx
# ---------------------------------------------------------------------------
async def _drive_uart_frame(dut, bits: list[int], div: int) -> None:
    for bit in bits:
        await FallingEdge(dut.clk)
        dut.rx.value = bit
        for _ in range(div):
            await RisingEdge(dut.clk)


@cocotb.test()
async def cocotb_uart_rx(dut) -> None:
    clk_hz = int(os.environ["CLK_HZ"])
    baud = int(os.environ["BAUD"])
    div = golden_uart.divisor(clk_hz, baud)

    dut.rx.value = 1
    dut.m_ready.value = 1
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)

    # Extra idle cycles to ensure sync2 is high and receiver is armed
    for _ in range(4):
        await RisingEdge(dut.clk)

    received: list[int] = []
    framing_errors = 0
    overruns = 0
    stop_monitor = False

    async def monitor() -> None:
        nonlocal framing_errors, overruns
        while not stop_monitor:
            await FallingEdge(dut.clk)
            await Timer(1, unit="ns")
            if int(dut.m_valid.value) and int(dut.m_ready.value):
                received.append(int(dut.m_data.value))
            await RisingEdge(dut.clk)
            await ReadOnly()
            if int(dut.framing_error.value):
                framing_errors += 1
            if int(dut.overrun.value):
                overruns += 1

    mon_task = cocotb.start_soon(monitor())

    rng = random.Random(99)
    expected = [0x00, 0xFF, 0x55, 0xAA] + [rng.randrange(256) for _ in range(8)]

    # Back-to-back valid frames
    for b in expected:
        await _drive_uart_frame(dut, golden_uart.frame_bits(b), div)
    for _ in range(div):
        await RisingEdge(dut.clk)

    assert received == expected
    assert framing_errors == 0
    assert overruns == 0

    # Start-bit glitch rejection (< HALF cycles low)
    await FallingEdge(dut.clk)
    dut.rx.value = 0
    for _ in range(max(1, div // 4)):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rx.value = 1
    for _ in range(div * 2):
        await RisingEdge(dut.clk)
    assert received == expected

    # Framing error: stop bit = 0, then hold low briefly before returning high
    bad_bits = golden_uart.frame_bits(0x5A)[:-1] + [0]
    await _drive_uart_frame(dut, bad_bits, div)
    for _ in range(div):
        await RisingEdge(dut.clk)
    assert framing_errors == 1
    assert received == expected  # bad byte dropped

    # Return line high to re-arm, then send valid byte
    await FallingEdge(dut.clk)
    dut.rx.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
    await _drive_uart_frame(dut, golden_uart.frame_bits(0xC3), div)
    for _ in range(div):
        await RisingEdge(dut.clk)
    expected.append(0xC3)
    assert received == expected
    assert framing_errors == 1

    # Overrun: stall m_ready = 0, send two bytes, verify first preserved and overrun pulsed
    await FallingEdge(dut.clk)
    dut.m_ready.value = 0
    await _drive_uart_frame(dut, golden_uart.frame_bits(0x11), div)
    await _drive_uart_frame(dut, golden_uart.frame_bits(0x22), div)
    for _ in range(div):
        await RisingEdge(dut.clk)
    assert overruns == 1
    await FallingEdge(dut.clk)
    dut.m_ready.value = 1
    for _ in range(4):
        await RisingEdge(dut.clk)
    expected.append(0x11)
    assert received == expected

    stop_monitor = True
    await mon_task


# ---------------------------------------------------------------------------
# uart_tx -> uart_rx loopback
# ---------------------------------------------------------------------------
@cocotb.test()
async def cocotb_uart_loopback(dut) -> None:
    clk_hz = int(os.environ["CLK_HZ"])
    baud = int(os.environ["BAUD"])
    div = golden_uart.divisor(clk_hz, baud)

    dut.s_data.value = 0
    dut.s_valid.value = 0
    dut.m_ready.value = 1
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _reset(dut)

    # Give uart_rx sync2 time to arm on idle high tx
    for _ in range(4):
        await RisingEdge(dut.clk)

    rng = random.Random(1234)
    tx_bytes = [0x00, 0xFF, 0x55, 0xAA] + [rng.randrange(256) for _ in range(12)]
    rx_bytes: list[int] = []

    async def rx_collector() -> None:
        while len(rx_bytes) < len(tx_bytes):
            await RisingEdge(dut.clk)
            await ReadOnly()
            assert int(dut.framing_error.value) == 0
            assert int(dut.overrun.value) == 0
            if int(dut.m_valid.value) and int(dut.m_ready.value):
                rx_bytes.append(int(dut.m_data.value))

    rx_task = cocotb.start_soon(rx_collector())

    for idx, b in enumerate(tx_bytes):
        while True:
            await FallingEdge(dut.clk)
            if int(dut.s_ready.value) == 1:
                break
        dut.s_data.value = b
        dut.s_valid.value = 1
        await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.s_valid.value = 0
        # Mix gaps and back-to-back transfers
        if idx < 4:
            for _ in range(div * 12):
                await RisingEdge(dut.clk)

    await rx_task
    assert rx_bytes == tx_bytes


# ---------------------------------------------------------------------------
# pytest entrypoints
# ---------------------------------------------------------------------------
_LOOPBACK_V = """\
module uart_loopback #(
    parameter CLK_HZ = 12_000_000,
    parameter BAUD   = 115_200
) (
    input  wire       clk,
    input  wire       rst,
    input  wire [7:0] s_data,
    input  wire       s_valid,
    output wire       s_ready,
    output wire [7:0] m_data,
    output wire       m_valid,
    input  wire       m_ready,
    output wire       framing_error,
    output wire       overrun
);
    wire line;
    uart_tx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_tx (
        .clk(clk), .rst(rst),
        .s_data(s_data), .s_valid(s_valid), .s_ready(s_ready),
        .tx(line)
    );
    uart_rx #(.CLK_HZ(CLK_HZ), .BAUD(BAUD)) u_rx (
        .clk(clk), .rst(rst),
        .rx(line),
        .m_data(m_data), .m_valid(m_valid), .m_ready(m_ready),
        .framing_error(framing_error), .overrun(overrun)
    );
endmodule
"""


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
@pytest.mark.parametrize("width,rst_val", [(1, 1), (8, 0xA5)])
def test_sync2(simulator: str, width: int, rst_val: int) -> None:
    run_cocotb(
        module_name="test_uart",
        sources=["sync2.v"],
        toplevel="sync2",
        parameters={"W": width, "RST_VAL": rst_val},
        simulator=simulator,
        testcase="cocotb_sync2",
        extra_env={"WIDTH": str(width), "RST_VAL": str(rst_val)},
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_uart_tx(simulator: str) -> None:
    clk_hz, baud = 12_000_000, 115_200
    run_cocotb(
        module_name="test_uart",
        sources=["uart_tx.v"],
        toplevel="uart_tx",
        parameters={"CLK_HZ": clk_hz, "BAUD": baud},
        simulator=simulator,
        testcase="cocotb_uart_tx",
        extra_env={"CLK_HZ": str(clk_hz), "BAUD": str(baud)},
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_uart_rx(simulator: str) -> None:
    clk_hz, baud = 12_000_000, 115_200
    run_cocotb(
        module_name="test_uart",
        sources=["uart_rx.v", "sync2.v"],
        toplevel="uart_rx",
        parameters={"CLK_HZ": clk_hz, "BAUD": baud},
        simulator=simulator,
        testcase="cocotb_uart_rx",
        extra_env={"CLK_HZ": str(clk_hz), "BAUD": str(baud)},
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_uart_loopback(simulator: str, tmp_path: Path) -> None:
    clk_hz, baud = 12_000_000, 115_200
    wrapper = tmp_path / "uart_loopback.v"
    wrapper.write_text(_LOOPBACK_V, encoding="utf-8")
    run_cocotb(
        module_name="test_uart",
        sources=[wrapper, "uart_tx.v", "uart_rx.v", "sync2.v"],
        toplevel="uart_loopback",
        parameters={"CLK_HZ": clk_hz, "BAUD": baud},
        simulator=simulator,
        testcase="cocotb_uart_loopback",
        extra_env={"CLK_HZ": str(clk_hz), "BAUD": str(baud)},
    )
