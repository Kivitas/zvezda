"""Bit-exact replay-injection test for ``fpga/rtl/zvezda_avionics.v``.

Compares raw CCSDS TM UART bytes produced by:
  1. ``golden.avionics.AvionicsGolden`` (pure-integer Python)
  2. Icarus Verilog 12.0 (cocotb, this file)
  3. Verilator 5.020 native C++ harness (``verilator_replay_tb.cpp`` via ``make sim-verilator``)

Also validates every emitted TM packet through ``zvezda.fpga.decoder.FpgaStreamDecoder``
and writes ``recordings/fpga_seu_masking.vcd`` capturing the injected SEU flip masked by
the 2-of-3 TMR voter.
"""
from __future__ import annotations

import os
import struct
from pathlib import Path

import cocotb
import pytest
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

from common import FPGA_DIR, run_cocotb
from golden import uart as golden_uart
from golden.avionics import AvionicsGolden
from golden.codes import (
    FAULT_TARGET_DUP_B,
    FAULT_TARGET_TMR_A,
    INJECT_KIND_POWER,
    INJECT_KIND_RESIDUAL,
    INJECT_KIND_THERMAL,
)
from zvezda.fpga import codes as fpga_codes
from zvezda.fpga.decoder import (
    FpgaStreamDecoder,
    ProbeChunk,
    encode_fault_inject,
    encode_heartbeat,
    encode_inject_sample,
    encode_probe_arm,
    encode_set_inject_mode,
    encode_set_load,
)
from zvezda.fpga.vcd import parse_vcd
from zvezda.messages import Envelope, SourceKind

REPO_ROOT = FPGA_DIR.parent
VCD_OUT = REPO_ROOT / "recordings" / "fpga_seu_masking.vcd"
TC_BIN_OUT = FPGA_DIR / "build" / "replay_tcs.bin"

SIM_CLK_HZ = 12_000_000
SIM_BAUD = 3_000_000
BIT_CYCLES = golden_uart.divisor(SIM_CLK_HZ, SIM_BAUD)
CLK_PERIOD_NS = 10  # arbitrary sim clock period; baud ratio is BIT_CYCLES

AVIONICS_PARAMS = {
    "CLK_HZ": SIM_CLK_HZ,
    "BAUD": SIM_BAUD,
    "FAULT_INJECT_EN": 1,
    "REPLAY_EN": 1,
    "THERM_PERSIST_TICKS": 2,
    "PWR_PERSIST_TICKS": 2,
    "HB_TIMEOUT_TICKS": 20,
    "AUTO_SELF_TEST": 1,
    "HB_REQUIRE_FROM_BOOT": 1,
    "SCRUB_EN": 1,
    "CUSUM_K": 32,
    "CUSUM_H": 305,
    "PROBE_DEPTH": 16,
}

RTL_SOURCES = (
    "sync2.v",
    "uart_rx.v",
    "uart_tx.v",
    "crc16.v",
    "ccsds_framer.v",
    "ccsds_deframer.v",
    "timestamp_unit.v",
    "sync_pulse.v",
    "echo_timer.v",
    "plausibility.v",
    "cusum_detector.v",
    "tmr_voter.v",
    "tmr_reg.v",
    "dup_compare.v",
    "fault_injector.v",
    "supervisor.v",
    "logic_probe.v",
    "i2c_master.v",
    "zvezda_avionics.v",
)


def build_replay_tcs() -> list[bytes]:
    """Deterministic TC packet sequence exercising replay, TMR masking, CUSUM, dup, bad CRC, SAFE."""
    bad_hb = bytearray(encode_heartbeat(seq=99, t_us=0))
    bad_hb[-1] ^= 0xFF  # corrupt CRC-16

    return [
        # 0: enter replay-injection mode (before 1 ms live tick_ms)
        encode_set_inject_mode(1, seq=0),
        # 1: heartbeat triggers AUTO_SELF_TEST BOOT -> NOMINAL + emits HK
        encode_heartbeat(seq=1),
        # 2: arm logic_probe (trigger on tmr_mismatch bit 4 = 0x0010, 3 pre-trigger samples -> 16 total)
        encode_probe_arm(0x0010, 3, seq=2),
        # 3: authorize heater_1 at 3000 mW -> heater_gate=1
        encode_set_load(2, 1, 3000, seq=3),
        # 4: nominal thermal sample (structure node 0: 55 C, below yellow 60 C)
        encode_inject_sample(INJECT_KIND_THERMAL, 0, 55 * 128, 1000, seq=4),
        # 5: nominal power sample (heater_1 group 2: 3000 mW)
        encode_inject_sample(INJECT_KIND_POWER, 2, 3000, 2000, seq=5),
        # 6: inject SEU bit-0 flip in TMR copy A -> masked! mode stays NOMINAL, heater_gate stays 1
        encode_fault_inject(FAULT_TARGET_TMR_A, 0, seq=6),
        # 7: HK confirms NOMINAL, heater_gate=1, tmr_mismatch_count=1
        encode_heartbeat(seq=7),
        # 8-9: residual drift triggering CUSUM alarm (g+ = 168 -> 336 > 305)
        encode_inject_sample(INJECT_KIND_RESIDUAL, 0, 200, 3000, seq=8),
        encode_inject_sample(INJECT_KIND_RESIDUAL, 0, 200, 4000, seq=9),
        # 10: arm one-shot fault on duplicate CUSUM lane B (bit 2)
        encode_fault_inject(FAULT_TARGET_DUP_B, 2, seq=10),
        # 11: residual sample hits dup_b mask -> dup_compare catches mismatch
        encode_inject_sample(INJECT_KIND_RESIDUAL, 0, 200, 5000, seq=11),
        # 12: corrupted CRC packet -> dropped silently, increments rx_crc_errors
        bytes(bad_hb),
        # 13-15: ramp structure node 0 smoothly (delta <= 10 C/sample) past red 70 C (2-tick persist -> SAFE)
        encode_inject_sample(INJECT_KIND_THERMAL, 0, 64 * 128, 6000, seq=12),
        encode_inject_sample(INJECT_KIND_THERMAL, 0, 72 * 128, 7000, seq=13),
        encode_inject_sample(INJECT_KIND_THERMAL, 0, 72 * 128, 8000, seq=14),
        # 16: power samples + final HK (reaches 16th probe sample -> dumps 2 x 0x270 PROBE chunks!)
        encode_inject_sample(INJECT_KIND_POWER, 2, 0, 9000, seq=15),
        encode_inject_sample(INJECT_KIND_POWER, 2, 0, 10000, seq=16),
        encode_heartbeat(seq=17),
    ]


def write_tc_bin(path: Path, pkts: list[bytes]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as fh:
        for pkt in pkts:
            fh.write(struct.pack(">I", len(pkt)))
            fh.write(pkt)


def run_golden(pkts: list[bytes]) -> bytes:
    model = AvionicsGolden(
        fault_inject_en=1,
        replay_en=1,
        therm_persist_ticks=2,
        pwr_persist_ticks=2,
        hb_timeout_ticks=20,
        auto_self_test=1,
        hb_require_from_boot=1,
        scrub_en=1,
        cusum_k=32,
        cusum_h=305,
        probe_depth=16,
        arm_switch=1,
    )
    out = bytearray()
    for pkt in pkts:
        out.extend(model.feed_bytes(pkt))
    return bytes(out)


class _UartRxDecoder:
    def __init__(self) -> None:
        self.state = 0
        self.cnt = 0
        self.bitn = 0
        self.shift = 0
        self.idle_cycles = 0
        self.bytes = bytearray()

    def step(self, tx_line: int) -> None:
        if self.state == 0:
            if tx_line == 0:
                self.state = 1
                self.cnt = 0
                self.idle_cycles = 0
            else:
                self.idle_cycles += 1
        elif self.state == 1:
            self.idle_cycles = 0
            if self.cnt == BIT_CYCLES // 2 - 1:
                self.cnt = 0
                self.bitn = 0
                self.state = 2 if tx_line == 0 else 0
            else:
                self.cnt += 1
        elif self.state == 2:
            self.idle_cycles = 0
            if self.cnt == BIT_CYCLES - 1:
                self.cnt = 0
                self.shift = ((self.shift >> 1) | ((tx_line & 1) << 7)) & 0xFF
                if self.bitn == 7:
                    self.state = 3
                else:
                    self.bitn += 1
            else:
                self.cnt += 1
        else:
            self.idle_cycles = 0
            if self.cnt == BIT_CYCLES - 1:
                self.cnt = 0
                self.state = 0
                if tx_line == 1:
                    self.bytes.append(self.shift)
            else:
                self.cnt += 1


class _VcdRecorder:
    """Compact change-only IEEE 1364 VCD recorder for SEU masking waveforms."""

    def __init__(self) -> None:
        self.specs = (
            ("mode", 3, "!"),
            ("heater_gate", 1, '"'),
            ("tmr_mismatch", 1, "#"),
            ("dup_mismatch", 1, "$"),
            ("fi_tmr_a", 16, "%"),
            ("fi_dup_b", 16, "&"),
            ("tmr_state_a", 16, "'"),
            ("tmr_state_b", 16, "("),
            ("tmr_state_c", 16, ")"),
            ("tmr_voted", 16, "*"),
            ("inject_mode", 1, "+"),
        )
        self.prev: list[int] | None = None
        self.lines = [
            "$version ZVEZDA zvezda_avionics replay $end",
            "$timescale 1ns $end",
            "$scope module zvezda_avionics $end",
        ]
        for name, width, vid in self.specs:
            self.lines.append(f"$var wire {width} {vid} {name} $end")
        self.lines.append("$upscope $end")
        self.lines.append("$enddefinitions $end")
        self.last_t = 0

    @staticmethod
    def _fmt(val: int, width: int, vid: str) -> str:
        if width == 1:
            return f"{val & 1}{vid}"
        return f"b{val & ((1 << width) - 1):0{width}b} {vid}"

    def record(self, cycle: int, dut) -> None:
        vals = [
            int(dut.dbg_mode.value),
            int(dut.dbg_heater_gate.value),
            int(dut.dbg_tmr_mismatch.value),
            int(dut.dbg_dup_mismatch.value),
            int(dut.dbg_fi_tmr_a.value),
            int(dut.dbg_fi_dup_b.value),
            int(dut.dbg_tmr_state_a.value),
            int(dut.dbg_tmr_state_b.value),
            int(dut.dbg_tmr_state_c.value),
            int(dut.dbg_tmr_voted.value),
            int(dut.dbg_inject_mode.value),
        ]
        t_ns = cycle * CLK_PERIOD_NS
        if self.prev is None:
            self.lines.append(f"#{t_ns}")
            self.lines.append("$dumpvars")
            for (_, width, vid), v in zip(self.specs, vals, strict=True):
                self.lines.append(self._fmt(v, width, vid))
            self.lines.append("$end")
            self.prev = vals
            self.last_t = t_ns
            return
        changed = []
        for idx, ((_, width, vid), v) in enumerate(zip(self.specs, vals, strict=True)):
            if v != self.prev[idx]:
                self.prev[idx] = v
                changed.append(self._fmt(v, width, vid))
        if changed:
            self.lines.append(f"#{t_ns}")
            self.lines.extend(changed)
            self.last_t = t_ns

    def write(self, path: Path, final_cycle: int) -> None:
        end_t = final_cycle * CLK_PERIOD_NS
        if end_t > self.last_t:
            self.lines.append(f"#{end_t}")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("\n".join(self.lines) + "\n", encoding="utf-8")


@cocotb.test()
async def cocotb_replay_bit_exact(dut) -> None:
    pkts = build_replay_tcs()
    expected_tm = run_golden(pkts)

    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    rx = _UartRxDecoder()
    vcd = _VcdRecorder()
    cycle = 0

    dut.rst.value = 1
    dut.uart_rx_i.value = 1
    dut.arm_switch_i.value = 1
    dut.sonar_echo_i.value = 0
    dut.i2c_sda_i.value = 1

    async def step_cycle(*, record: bool = True) -> None:
        nonlocal cycle
        await RisingEdge(dut.clk)
        await ReadOnly()
        if record:
            rx.step(int(dut.uart_tx_o.value))
            vcd.record(cycle, dut)
        cycle += 1

    for _ in range(6):
        await step_cycle(record=False)
    await FallingEdge(dut.clk)
    dut.rst.value = 0

    # Wait for ccsds_framer 128-cycle seq_mem clear
    for _ in range(140):
        await step_cycle()

    async def send_byte(b: int) -> None:
        for level in golden_uart.frame_bits(b):
            await FallingEdge(dut.clk)
            dut.uart_rx_i.value = level
            for _ in range(BIT_CYCLES):
                await step_cycle()

    settle_idle = 25 * BIT_CYCLES
    min_wait = 30 * BIT_CYCLES
    for pkt in pkts:
        for b in pkt:
            await send_byte(b)
        waited = 0
        while waited < min_wait or rx.idle_cycles < settle_idle:
            await step_cycle()
            waited += 1
            if waited > 2000 * BIT_CYCLES:
                break

    tail = 0
    while rx.idle_cycles < 40 * BIT_CYCLES and tail < 4000 * BIT_CYCLES:
        await step_cycle()
        tail += 1

    got_tm = bytes(rx.bytes)
    vcd_path = Path(os.environ.get("VCD_OUT", str(VCD_OUT)))
    vcd.write(vcd_path, cycle)

    assert int(dut.dbg_mode.value) == fpga_codes.MODE_SAFE
    assert int(dut.dbg_heater_gate.value) == 0
    assert int(dut.dbg_tmr_mismatch_count.value) == 1
    assert int(dut.dbg_dup_mismatch_count.value) >= 1

    if got_tm != expected_tm:
        # Provide helpful packet-level diff on mismatch
        dec_g = FpgaStreamDecoder()
        dec_r = FpgaStreamDecoder()
        ig = dec_g.feed(expected_tm)
        ir = dec_r.feed(got_tm)
        raise AssertionError(
            f"TM byte mismatch: got {len(got_tm)}B vs expected {len(expected_tm)}B\n"
            f"  golden ({len(ig)} pkts): {[(type(x).__name__, getattr(x, 'source_id', 'PROBE')) for x in ig]}\n"
            f"  rtl    ({len(ir)} pkts): {[(type(x).__name__, getattr(x, 'source_id', 'PROBE')) for x in ir]}"
        )


def test_golden_decodes_cleanly() -> None:
    pkts = build_replay_tcs()
    tm = run_golden(pkts)
    dec = FpgaStreamDecoder()
    items = dec.feed(tm)
    assert dec.crc_errors == 0
    assert dec.decode_errors == 0
    assert dec.dropped_bytes == 0

    probe_chunks = [x for x in items if isinstance(x, ProbeChunk)]
    envelopes = [x for x in items if isinstance(x, Envelope)]
    assert len(envelopes) > 10
    assert all(e.kind == SourceKind.FPGA for e in envelopes)
    assert len(probe_chunks) == 2
    assert probe_chunks[0].index == 0 and probe_chunks[0].count == 8
    assert probe_chunks[1].index == 8 and probe_chunks[1].count == 8

    # Verify probe triggered specifically on the masked TMR flip (3 pre-samples had tmr_mismatch=0)
    all_samples = list(probe_chunks[0].samples) + list(probe_chunks[1].samples)
    assert all(((w >> 4) & 1) == 0 for w in all_samples[:3]), "expected 3 pre-trigger samples"
    trig = all_samples[3]
    assert ((trig >> 4) & 1) == 1  # tmr_mismatch (0x0010)
    assert ((trig >> 6) & 1) == 1  # fi_active (0x0040)
    assert ((trig >> 7) & 1) == 1  # inject_mode
    assert (trig & 0x7) == fpga_codes.MODE_NOMINAL  # mode[2:0]
    assert ((trig >> 3) & 1) == 1  # heater_gate
    assert ((trig >> 8) & 0xFF) != ((trig >> 16) & 0xFF)  # tmr_state_a != tmr_state_b
    # Next sample is scrubbed/healed
    assert ((all_samples[4] >> 4) & 1) == 0
    assert ((all_samples[4] >> 6) & 1) == 0
    # Verify dup_mismatch (bit 5 = 0x0020) appears on TC #11 residual sample
    assert any(((w >> 5) & 1) == 1 for w in all_samples[5:])

    # Verify HK after TMR flip reports NOMINAL, heater_gate=1, tmr_mismatch_count=1
    hks = [e.payload.params for e in envelopes if hasattr(e.payload, "params") and "rx_crc_errors" in e.payload.params]
    assert len(hks) == 3
    assert hks[1]["mode"] == fpga_codes.MODE_NOMINAL + fpga_codes.MODE_PROTO_OFFSET
    assert hks[1]["tmr_mismatch_count"] == 1
    assert int(hks[1]["flags"]) & fpga_codes.HK_FLAG_HEATER_GATE
    assert hks[2]["mode"] == fpga_codes.MODE_SAFE + fpga_codes.MODE_PROTO_OFFSET
    assert not (int(hks[2]["flags"]) & fpga_codes.HK_FLAG_HEATER_GATE)
    assert hks[2]["dup_mismatch_count"] >= 1
    assert hks[2]["rx_crc_errors"] == 1


@pytest.mark.parametrize("sim", ["icarus"])
def test_avionics_replay(sim: str) -> None:
    write_tc_bin(TC_BIN_OUT, build_replay_tcs())
    run_cocotb(
        "test_avionics_replay",
        RTL_SOURCES,
        "zvezda_avionics",
        parameters=AVIONICS_PARAMS,
        simulator=sim,
        extra_env={"VCD_OUT": str(VCD_OUT)},
    )
    assert VCD_OUT.is_file()
    parsed = parse_vcd(VCD_OUT)
    assert len(parsed["signals"]) == 11
    labels = {ev["label"] for ev in parsed["events"]}
    assert "Fault injected" in labels
    assert "SEU mismatch" in labels


def test_golden_safety_and_parity_fixes() -> None:
    """Quick checks for arm_switch FI gate, sup_tick_div_ms, POWER_FLAG_FAULTED, dup_b clear, and SEU_DUP sign extension."""
    from zvezda.ccsds.packet import PacketFramer

    # 1. Disarmed (arm_switch=0) rejects FAULT_INJECT with status=2 (DISABLED)
    m_dis = AvionicsGolden(fault_inject_en=1, arm_switch=0, therm_persist_ticks=1, pwr_persist_ticks=2)
    pf1 = PacketFramer()
    pkts1 = pf1.feed(m_dis.feed_bytes(encode_fault_inject(FAULT_TARGET_TMR_A, 0, seq=0)))
    assert len(pkts1) == 1 and pkts1[0].apid == fpga_codes.APID_TM_TC_ACK
    _tc_apid, _tc_seq, status, reason = struct.unpack(">HHBB", pkts1[0].payload)
    assert status == fpga_codes.TC_ACK_REJECTED
    assert reason == fpga_codes.TC_REASON_DISABLED
    assert m_dis.sup.tmr.mismatch_count == 0

    # 2. sup_tick_div_ms=500 only advances supervisor on >= 500_000 us steps
    m_div = AvionicsGolden(sup_tick_div_ms=500, therm_persist_ticks=1, pwr_persist_ticks=2, hb_timeout_ticks=11)
    m_div.feed_bytes(encode_set_inject_mode(1, seq=0))
    m_div.feed_bytes(encode_heartbeat(seq=1))
    m_div.feed_bytes(encode_inject_sample(INJECT_KIND_THERMAL, 0, 72 * 128, 1000, seq=2))
    assert m_div.sup.outputs().mode == fpga_codes.MODE_NOMINAL  # 1 ms < 500 ms
    m_div.feed_bytes(encode_inject_sample(INJECT_KIND_THERMAL, 0, 72 * 128, 499_999, seq=3))
    assert m_div.sup.outputs().mode == fpga_codes.MODE_NOMINAL
    m_div.feed_bytes(encode_inject_sample(INJECT_KIND_THERMAL, 0, 72 * 128, 500_000, seq=4))
    assert m_div.sup.outputs().mode == fpga_codes.MODE_SAFE

    # 3. POWER_FLAG_FAULTED (0x04) set in 0x211 POWER after switchable overcurrent trip
    m_pw = AvionicsGolden(therm_persist_ticks=2, pwr_persist_ticks=2, hb_timeout_ticks=20)
    m_pw.feed_bytes(encode_set_inject_mode(1, seq=0))
    m_pw.feed_bytes(encode_heartbeat(seq=1))
    m_pw.feed_bytes(encode_set_load(3, 1, 1500, seq=2))  # payload
    m_pw.feed_bytes(encode_inject_sample(INJECT_KIND_POWER, 3, 2500, 1000, seq=3))
    m_pw.feed_bytes(encode_inject_sample(INJECT_KIND_POWER, 3, 2500, 2000, seq=4))
    tm_after = m_pw.feed_bytes(encode_inject_sample(INJECT_KIND_POWER, 3, 2500, 3000, seq=5))
    pf_pw = PacketFramer()
    pw_pkts = [p for p in pf_pw.feed(tm_after) if p.apid == fpga_codes.APID_TM_POWER]
    assert len(pw_pkts) == 1
    _grp, pw_flags, _mw = struct.unpack(">BBH", pw_pkts[0].payload)
    assert pw_flags & fpga_codes.POWER_FLAG_FAULTED

    # 4. dup_b_mask cleared on SET_INJECT_MODE(1), and negative residuals sign-extended in SEU_DUP_MISMATCH
    m_dup = AvionicsGolden(fault_inject_en=1, arm_switch=1)
    m_dup.feed_bytes(encode_fault_inject(FAULT_TARGET_DUP_B, 2, seq=0))
    assert m_dup.dup_b_mask == (1 << 2)
    m_dup.feed_bytes(encode_set_inject_mode(1, seq=1))
    assert m_dup.dup_b_mask == 0
    m_dup.feed_bytes(encode_fault_inject(FAULT_TARGET_DUP_B, 1, seq=2))
    tm_neg = m_dup.feed_bytes(encode_inject_sample(INJECT_KIND_RESIDUAL, 0, -100, 1000, seq=3))
    dec_dup = FpgaStreamDecoder()
    evs = [
        x.payload
        for x in dec_dup.feed(tm_neg)
        if hasattr(x, "payload") and getattr(x.payload, "code", None) == "SEU_DUP_MISMATCH"
    ]
    assert len(evs) == 1
    assert evs[0].data["value"] == -100
    assert evs[0].data["limit"] == (((-100) & 0xFFFF) ^ 2) - 0x10000

    # 5. Rejected INJECT_SAMPLE (BAD_NODE/BAD_GROUP/BAD_TARGET) must not advance replay timestamps
    from zvezda.ccsds.packet import TC as CCSDS_TC, encode as ccsds_encode

    m_rej = AvionicsGolden(sup_tick_div_ms=1, therm_persist_ticks=1)
    m_rej.feed_bytes(encode_set_inject_mode(1, seq=0))
    m_rej.feed_bytes(encode_heartbeat(seq=1))
    m_rej.feed_bytes(encode_inject_sample(INJECT_KIND_THERMAL, 0, 25 * 128, 1000, seq=2))
    assert m_rej.inject_time_us == 1000
    assert m_rej.last_tick_t_us == 1000
    for kind, sid, exp_reason, seq in (
        (INJECT_KIND_THERMAL, 10, fpga_codes.TC_REASON_BAD_NODE, 3),
        (INJECT_KIND_POWER, 4, fpga_codes.TC_REASON_BAD_GROUP, 4),
        (9, 0, fpga_codes.TC_REASON_BAD_TARGET, 5),
    ):
        raw_tc = (
            encode_inject_sample(kind, sid, 0, 99999, seq=seq)
            if kind in (INJECT_KIND_THERMAL, INJECT_KIND_POWER, INJECT_KIND_RESIDUAL)
            else ccsds_encode(
                fpga_codes.APID_TC_INJECT_SAMPLE,
                seq,
                99999,
                struct.pack(">BBHI", kind, sid, 0, 99999),
                packet_type=CCSDS_TC,
            )
        )
        tm_rej = m_rej.feed_bytes(raw_tc)
        pf_rej = PacketFramer()
        rej_pkts = pf_rej.feed(tm_rej)
        assert len(rej_pkts) == 1 and rej_pkts[0].apid == fpga_codes.APID_TM_TC_ACK
        assert rej_pkts[0].t_us == 1000
        _, _, rej_status, rej_rsn = struct.unpack(">HHBB", rej_pkts[0].payload)
        assert rej_status == fpga_codes.TC_ACK_REJECTED and rej_rsn == exp_reason
        assert m_rej.inject_time_us == 1000
        assert m_rej.last_tick_t_us == 1000

    # 6. AvionicsGolden accepts optional cusum_g_w and saturates accumulator accordingly
    m_gw = AvionicsGolden(cusum_g_w=17, cusum_k=0, cusum_h=305)
    assert m_gw.cusum_a.g_max == (1 << 17) - 1
    assert m_gw.cusum_b.g_max == (1 << 17) - 1
    m_gw.feed_bytes(encode_set_inject_mode(1, seq=0))
    tm_gw = b""
    for i in range(5):
        tm_gw = m_gw.feed_bytes(encode_inject_sample(INJECT_KIND_RESIDUAL, 0, 32767, 1000 * (i + 1), seq=i + 1))
    pf_gw = PacketFramer()
    cs_pkts = [p for p in pf_gw.feed(tm_gw) if p.apid == fpga_codes.APID_TM_CUSUM]
    assert len(cs_pkts) == 1
    _, _, _, g_pos, g_neg = struct.unpack(">BBHII", cs_pkts[0].payload)
    assert g_pos == (1 << 17) - 1 and g_neg == 0


if __name__ == "__main__":
    import sys

    for _p in (Path(__file__).resolve().parent, FPGA_DIR, REPO_ROOT / "core"):
        if str(_p) not in sys.path:
            sys.path.insert(0, str(_p))

    if len(sys.argv) >= 2 and sys.argv[1] == "--emit-tc":
        out_path = Path(sys.argv[2]) if len(sys.argv) >= 3 else TC_BIN_OUT
        write_tc_bin(out_path, build_replay_tcs())
        print(f"Wrote {len(build_replay_tcs())} TC packets to {out_path}")
    elif len(sys.argv) >= 2 and sys.argv[1] == "--compare":
        dut_tm_path = Path(sys.argv[2])
        pkts = build_replay_tcs()
        expected = run_golden(pkts)
        got = dut_tm_path.read_bytes()
        if got != expected:
            dec_g = FpgaStreamDecoder()
            dec_r = FpgaStreamDecoder()
            ig = dec_g.feed(expected)
            ir = dec_r.feed(got)
            raise SystemExit(
                f"FAIL: byte mismatch got={len(got)}B expected={len(expected)}B "
                f"(golden_pkts={len(ig)}, dut_pkts={len(ir)})"
            )
        dec = FpgaStreamDecoder()
        items = dec.feed(got)
        assert dec.crc_errors == 0 and dec.decode_errors == 0 and dec.dropped_bytes == 0
        print(f"PASS: byte-exact match ({len(got)} bytes, {len(items)} CCSDS TM packets)")
