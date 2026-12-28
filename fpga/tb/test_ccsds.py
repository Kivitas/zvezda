"""cocotb + pytest tests for ccsds_framer and ccsds_deframer."""
from __future__ import annotations

import os
import random

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import run_cocotb
from golden import ccsds as golden_ccsds
from zvezda.ccsds import packet as ccsds_pkt

CLK_PERIOD_NS = 10


# ---------------------------------------------------------------------------
# ccsds_framer
# ---------------------------------------------------------------------------
async def _framer_reset(dut) -> None:
    dut.rst.value = 1
    dut.s_apid.value = 0
    dut.s_type.value = 0
    dut.s_time.value = 0
    dut.s_data.value = 0
    dut.s_valid.value = 0
    dut.s_last.value = 0
    dut.s_empty.value = 0
    dut.m_ready.value = 1
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def _framer_send_and_collect(
    dut,
    apid: int,
    ptype: int,
    t_us: int,
    payload: bytes,
    backpressure_pattern: list[int] | None = None,
) -> tuple[bytes, int]:
    """Feed one packet into ccsds_framer and return (emitted_bytes, overflow_pulses)."""
    overflows = 0
    out = bytearray()
    bp_idx = 0

    async def monitor_out() -> None:
        nonlocal overflows, bp_idx
        done = False
        while not done:
            await FallingEdge(dut.clk)
            if backpressure_pattern is not None:
                ready_now = backpressure_pattern[bp_idx % len(backpressure_pattern)]
                bp_idx += 1
            else:
                ready_now = 1
            dut.m_ready.value = ready_now

            held_valid = int(dut.m_valid.value)
            held_data = int(dut.m_data.value) if held_valid else 0
            held_last = int(dut.m_last.value) if held_valid else 0

            await RisingEdge(dut.clk)
            await ReadOnly()
            if int(dut.overflow.value):
                overflows += 1
                done = True
                continue
            if held_valid and ready_now:
                out.append(held_data)
                if held_last:
                    done = True
            elif held_valid and not ready_now:
                # Output must stay stable while stalled
                assert int(dut.m_valid.value) == 1
                assert int(dut.m_data.value) == held_data
                assert int(dut.m_last.value) == held_last

    mon_task = cocotb.start_soon(monitor_out())

    # Feed input beats
    if len(payload) == 0:
        while True:
            await FallingEdge(dut.clk)
            if int(dut.s_ready.value) == 1:
                break
        dut.s_apid.value = apid
        dut.s_type.value = ptype
        dut.s_time.value = t_us
        dut.s_data.value = 0
        dut.s_valid.value = 1
        dut.s_last.value = 1
        dut.s_empty.value = 1
        await RisingEdge(dut.clk)
    else:
        for idx, b in enumerate(payload):
            while True:
                await FallingEdge(dut.clk)
                if int(dut.s_ready.value) == 1:
                    break
            dut.s_apid.value = apid
            dut.s_type.value = ptype
            dut.s_time.value = t_us
            dut.s_data.value = b
            dut.s_valid.value = 1
            dut.s_empty.value = 0
            dut.s_last.value = 1 if idx == len(payload) - 1 else 0
            await RisingEdge(dut.clk)

    await FallingEdge(dut.clk)
    dut.s_valid.value = 0
    dut.s_last.value = 0
    dut.s_empty.value = 0

    await mon_task
    await FallingEdge(dut.clk)
    dut.m_ready.value = 1
    return bytes(out), overflows


@cocotb.test()
async def cocotb_ccsds_framer(dut) -> None:
    max_payload = int(os.environ["MAX_PAYLOAD"])
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _framer_reset(dut)

    # Confirm s_ready stays 0 during 128-cycle BRAM clear, then rises
    await ReadOnly()
    assert int(dut.s_ready.value) == 0
    clear_cycles = 0
    while int(dut.s_ready.value) == 0:
        await RisingEdge(dut.clk)
        await ReadOnly()
        clear_cycles += 1
        assert clear_cycles <= 130
    assert clear_cycles == 128

    gf = golden_ccsds.Framer(max_payload=max_payload)
    seq_expected = [0] * golden_ccsds.SEQ_SLOTS
    rng = random.Random(77)

    cases: list[tuple[int, int, int, bytes, list[int] | None]] = [
        (0x210, ccsds_pkt.TM, 0x0123456789ABCDEF, b"", None),
        (0x210, ccsds_pkt.TM, 0x0000000000000001, b"\x42", None),
        (0x211, ccsds_pkt.TM, 0x1122334455667788, b"\xDE\xAD\xBE\xEF", None),
        (0x210, ccsds_pkt.TM, 0x0000000000001000, bytes(rng.randrange(256) for _ in range(17)), [1, 0, 0, 1]),
        (0x280, ccsds_pkt.TC, 0xFEDCBA9876543210, b"\x01\x02\x03", [0, 1]),
        (0x220, ccsds_pkt.TM, 0x0000000000ABCDEF, bytes(rng.randrange(256) for _ in range(max_payload)), [1, 1, 0]),
    ]

    for apid, ptype, t_us, payload, bp in cases:
        rtl_bytes, ovf = await _framer_send_and_collect(dut, apid, ptype, t_us, payload, bp)
        assert ovf == 0
        golden_bytes = gf.frame(apid, t_us, payload, packet_type=ptype)
        slot = apid % golden_ccsds.SEQ_SLOTS
        direct_bytes = ccsds_pkt.encode(apid, seq_expected[slot], t_us, payload, packet_type=ptype)
        seq_expected[slot] = (seq_expected[slot] + 1) % 0x4000
        assert rtl_bytes == golden_bytes == direct_bytes

    # Overflow (> MAX_PAYLOAD): pulses overflow, emits no bytes, does NOT advance seq count
    for over_len in (max_payload + 1, max_payload + 7):
        ovf_payload = bytes(rng.randrange(256) for _ in range(over_len))
        rtl_bytes, ovf = await _framer_send_and_collect(dut, 0x220, ccsds_pkt.TM, 0x55, ovf_payload)
        assert ovf == 1
        assert rtl_bytes == b""
        assert gf.frame(0x220, 0x55, ovf_payload, packet_type=ccsds_pkt.TM) == b""

    # Next valid packet on APID 0x220 still gets seq_expected[0x220 % 128] == 1
    rtl_bytes, ovf = await _framer_send_and_collect(dut, 0x220, ccsds_pkt.TM, 0x999, b"\xAA\xBB")
    assert ovf == 0
    assert rtl_bytes == gf.frame(0x220, 0x999, b"\xAA\xBB", packet_type=ccsds_pkt.TM)
    assert rtl_bytes == ccsds_pkt.encode(0x220, seq_expected[0x220 % 128], 0x999, b"\xAA\xBB", packet_type=ccsds_pkt.TM)


# ---------------------------------------------------------------------------
# ccsds_deframer
# ---------------------------------------------------------------------------
async def _deframer_reset(dut) -> None:
    dut.rst.value = 1
    dut.s_data.value = 0
    dut.s_valid.value = 0
    dut.m_ready.value = 1
    for _ in range(3):
        await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def _deframer_run_stream(
    dut,
    stream: bytes,
    expected_packets: int,
    backpressure_pattern: list[int] | None = None,
) -> tuple[list[tuple[int, int, bytes]], int, int]:
    """Feed ``stream`` into ccsds_deframer and collect ``expected_packets`` outputs."""
    packets: list[tuple[int, int, bytes]] = []
    cur_payload = bytearray()
    crc_pulses = 0
    bp_idx = 0

    async def driver() -> None:
        for b in stream:
            while True:
                await FallingEdge(dut.clk)
                if int(dut.s_ready.value) == 1:
                    break
            dut.s_data.value = b
            dut.s_valid.value = 1
            await RisingEdge(dut.clk)
        await FallingEdge(dut.clk)
        dut.s_valid.value = 0

    async def monitor() -> None:
        nonlocal crc_pulses, bp_idx, cur_payload
        idle_after_tx = 0
        tx_done = False
        while len(packets) < expected_packets or not tx_done or idle_after_tx < 40:
            await FallingEdge(dut.clk)
            if backpressure_pattern is not None:
                ready_now = backpressure_pattern[bp_idx % len(backpressure_pattern)]
                bp_idx += 1
            else:
                ready_now = 1
            dut.m_ready.value = ready_now

            held_valid = int(dut.m_valid.value)
            if held_valid:
                held_apid = int(dut.m_apid.value)
                held_seq = int(dut.m_seq.value)
                held_len = int(dut.m_len.value)
                held_last = int(dut.m_last.value)
                held_empty = int(dut.m_empty.value)
                held_data = 0 if held_empty else int(dut.m_data.value)
            else:
                held_apid = held_seq = held_len = held_last = held_empty = held_data = 0

            await RisingEdge(dut.clk)
            await ReadOnly()
            if int(dut.crc_error.value):
                crc_pulses += 1

            if held_valid and ready_now:
                if held_empty:
                    assert held_len == 0
                    assert held_last == 1
                    assert len(cur_payload) == 0
                    packets.append((held_apid, held_seq, b""))
                else:
                    cur_payload.append(held_data)
                    if held_last:
                        assert len(cur_payload) == held_len
                        packets.append((held_apid, held_seq, bytes(cur_payload)))
                        cur_payload = bytearray()
                idle_after_tx = 0
            elif held_valid and not ready_now:
                # Verify outputs stay stable under backpressure
                assert int(dut.m_valid.value) == 1
                assert int(dut.m_apid.value) == held_apid
                assert int(dut.m_seq.value) == held_seq
                assert int(dut.m_len.value) == held_len
                if not held_empty:
                    assert int(dut.m_data.value) == held_data
                assert int(dut.m_last.value) == held_last
                assert int(dut.m_empty.value) == held_empty
            elif drv_task.done():
                tx_done = True
                idle_after_tx += 1

    drv_task = cocotb.start_soon(driver())
    await monitor()
    await drv_task
    await FallingEdge(dut.clk)
    dut.m_ready.value = 1
    return packets, crc_pulses, int(dut.crc_errors.value)


@cocotb.test()
async def cocotb_ccsds_deframer(dut) -> None:
    max_payload = int(os.environ["MAX_PAYLOAD"])
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    await _deframer_reset(dut)
    await ReadOnly()
    assert int(dut.crc_errors.value) == 0

    gd = golden_ccsds.Deframer(max_payload=max_payload)
    rng = random.Random(314)

    # 1. Valid TC packets across APIDs 0x280-0x2FF (empty, 1-byte, multi-byte, max_payload, back-to-back)
    valid_pkts = [
        (0x280, 0, 100, b"\x01\x00\x03\xE8"),
        (0x281, 1, 200, b""),
        (0x283, 42, 300, b"\x7F"),
        (0x2FF, 0x3FFF, 400, bytes(rng.randrange(256) for _ in range(max_payload))),
    ]
    stream1 = b"".join(
        ccsds_pkt.encode(apid, seq, t_us, pay, packet_type=ccsds_pkt.TC)
        for apid, seq, t_us, pay in valid_pkts
    )
    golden_out1 = gd.feed(stream1)
    assert [(p.apid, p.seq, p.payload) for p in golden_out1] == [
        (a, s, pay) for a, s, _, pay in valid_pkts
    ]

    rtl_out1, crc_pulses1, crc_total1 = await _deframer_run_stream(
        dut, stream1, expected_packets=len(valid_pkts)
    )
    assert rtl_out1 == [(p.apid, p.seq, p.payload) for p in golden_out1]
    assert crc_pulses1 == 0
    assert crc_total1 == gd.crc_errors == 0

    # 2. Invalid/rejected packets + leading garbage + bad CRC + false header rewind + backpressure
    # (a) TM packet (APID 0x210, type=0) -> header rejected, no crc_error
    tm_pkt = ccsds_pkt.encode(0x210, 0, 10, b"\x11\x22", packet_type=ccsds_pkt.TM)
    # (b) Bad CRC on TC 0x282 -> increments crc_errors, drops packet
    good_for_corrupt = bytearray(ccsds_pkt.encode(0x282, 5, 50, b"\xAA\xBB", packet_type=ccsds_pkt.TC))
    good_for_corrupt[-1] ^= 0x01
    bad_crc_pkt = bytes(good_for_corrupt)
    # (c) False header (plausible 6-byte TC header with len=9, i.e. 16 total bytes) whose
    #     2nd byte onward begins a REAL valid TC packet!
    hidden_real = ccsds_pkt.encode(0x286, 9, 999, b"\x01", packet_type=ccsds_pkt.TC)
    # 2-byte false prefix (0x1A, 0x80 -> TC APID 0x280) + first 14 bytes of hidden_real forms a
    # 16-byte false candidate with len=9 (bytes 0x1A, 0x80, 0xC0, 0x00, 0x00, 0x09, ...).
    # Build false 6-byte header + 10 bytes from hidden_real? Even simpler:
    # False 6-byte header [1A 80 C0 00 00 09] followed immediately by hidden_real!
    # The false header takes 6 + 10 = 16 bytes (consumes first 10 bytes of hidden_real), fails CRC,
    # rewinds 1 byte at a time, skips the remaining 5 false-header bytes via bad_header, and finds hidden_real!
    false_hdr = bytes([0x1A, 0x80, 0xC0, 0x00, 0x00, 0x09])
    # (d) Over-length TC header (len = max_payload + 10 > MAXLEN) -> rejected at off==5, no crc_error
    too_long = ccsds_pkt.encode(0x284, 7, 77, b"\x00" * (max_payload + 1), packet_type=ccsds_pkt.TC)
    # (e) Trailing empty TC packet
    trailing_empty = ccsds_pkt.encode(0x282, 6, 888, b"", packet_type=ccsds_pkt.TC)

    leading_garbage = bytes([0x00, 0xFF, 0x55, 0x1A, 0x10])
    stream2 = leading_garbage + tm_pkt + bad_crc_pkt + too_long + false_hdr + hidden_real + trailing_empty

    golden_out2 = gd.feed(stream2)
    rtl_out2, crc_pulses2, crc_total2 = await _deframer_run_stream(
        dut,
        stream2,
        expected_packets=len(golden_out2),
        backpressure_pattern=[1, 0, 0, 1],
    )
    assert rtl_out2 == [(p.apid, p.seq, p.payload) for p in golden_out2]
    assert rtl_out2 == [(0x286, 9, b"\x01"), (0x282, 6, b"")]
    assert crc_pulses2 == 2
    assert crc_total2 == gd.crc_errors == 2


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_ccsds_framer(simulator: str) -> None:
    max_payload = 64
    run_cocotb(
        module_name="test_ccsds",
        sources=["ccsds_framer.v", "crc16.v"],
        toplevel="ccsds_framer",
        parameters={"MAX_PAYLOAD": max_payload},
        simulator=simulator,
        testcase="cocotb_ccsds_framer",
        extra_env={"MAX_PAYLOAD": str(max_payload)},
    )


@pytest.mark.parametrize("simulator", ["icarus", "verilator"])
def test_ccsds_deframer(simulator: str) -> None:
    max_payload = 32
    run_cocotb(
        module_name="test_ccsds",
        sources=["ccsds_deframer.v", "crc16.v"],
        toplevel="ccsds_deframer",
        parameters={"MAX_PAYLOAD": max_payload, "AW": 8},
        simulator=simulator,
        testcase="cocotb_ccsds_deframer",
        extra_env={"MAX_PAYLOAD": str(max_payload)},
    )
