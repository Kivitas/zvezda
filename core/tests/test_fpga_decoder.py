"""Tests for zvezda.fpga (TM/TC codec, stream ingest, VCD, API endpoints, ZV-FDIR-003)."""
from __future__ import annotations

import asyncio
import io
import json
import shutil
import struct
import subprocess
import sys
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

from zvezda.api import app as app_mod
from zvezda.ccsds.packet import TC, TM, PacketError, decode, encode
from zvezda.fpga import (
    DEFAULT_PROBE_SIGNALS,
    FpgaStreamDecoder,
    FpgaStreamIngest,
    ProbeChunk,
    ProbeSignal,
    codes,
    decode_cusum_flags,
    decode_echo_flags,
    decode_fpga_packet,
    decode_hk_flags,
    decode_power_flags,
    decode_probe_packet,
    decode_thermal_flags,
    encode_fault_inject,
    encode_heartbeat,
    encode_inject_sample,
    encode_mode_recover,
    encode_probe_arm,
    encode_set_inject_mode,
    encode_set_load,
    parse_vcd,
    probe_samples_to_vcd,
    resolve_group_name,
    resolve_node_name,
    thermal_plausibility_warnings,
)
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    Mode,
    ModeChange,
    PowerReading,
    Severity,
    SourceKind,
    TcReport,
    ThermalReading,
)
from zvezda.sim.plant import REPO_ROOT


def _tm(apid: int, payload: bytes, *, seq: int = 7, t_us: int = 123_456) -> bytes:
    return encode(apid, seq, t_us, payload, packet_type=TM)


# --------------------------------------------------------------------------- name resolution
def test_resolve_node_and_group_names_match_gen_fpga_config() -> None:
    expected_nodes = (
        "structure",
        "battery",
        "regulator",
        "mcu",
        "fpga",
        "radio",
        "payload",
        "radiator",
        "panel_pz",
        "panel_nz",
    )
    for idx, name in enumerate(expected_nodes):
        assert resolve_node_name(idx) == name
    assert resolve_node_name(99) == "node_99"
    assert resolve_node_name(-1) == "node_-1"

    # Groups are sorted alphabetically to match tools/gen_fpga_config.py / zv_sup_cfg.vh
    expected_groups = ("bus_3v3", "bus_5v", "heater_1", "payload")
    for idx, name in enumerate(expected_groups):
        assert resolve_group_name(idx) == name
    assert resolve_group_name(12) == "group_12"


# --------------------------------------------------------------------------- TC encoders (0x280-0x286)
def test_tc_encoders_wire_layouts() -> None:
    p = decode(encode_set_load(2, True, 4500, seq=11, t_us=500))
    assert (p.packet_type, p.apid, p.seq, p.t_us) == (TC, codes.APID_TC_SET_LOAD, 11, 500)
    assert p.payload == struct.pack(">BBH", 2, 1, 4500)

    p = decode(encode_set_load(0, False, 0, seq=12, t_us=501))
    assert p.payload == struct.pack(">BBH", 0, 0, 0)

    p = decode(encode_heartbeat(seq=13, t_us=502))
    assert (p.packet_type, p.apid, p.seq, p.t_us, p.payload) == (TC, codes.APID_TC_HEARTBEAT, 13, 502, b"")

    p = decode(encode_mode_recover(seq=14, t_us=503))
    assert (p.packet_type, p.apid, p.seq, p.t_us, p.payload) == (
        TC,
        codes.APID_TC_MODE_RECOVER,
        14,
        503,
        b"",
    )

    # INJECT_SAMPLE: signed thermal (kind=0), unsigned power (kind=1), signed residual (kind=2)
    p = decode(encode_inject_sample(codes.INJECT_KIND_THERMAL, 4, -5136, 900_000, seq=15))
    assert (p.packet_type, p.apid, p.seq, p.t_us) == (TC, codes.APID_TC_INJECT_SAMPLE, 15, 900_000)
    assert p.payload == struct.pack(">BBhI", 0, 4, -5136, 900_000)

    p = decode(encode_inject_sample(codes.INJECT_KIND_POWER, 1, 50000, 900_100, seq=16, t_us=999_999))
    assert (p.packet_type, p.apid, p.seq, p.t_us) == (TC, codes.APID_TC_INJECT_SAMPLE, 16, 999_999)
    assert p.payload == struct.pack(">BBHI", 1, 1, 50000, 900_100)

    p = decode(encode_inject_sample(codes.INJECT_KIND_RESIDUAL, 3, -128, 900_200, seq=17))
    assert p.payload == struct.pack(">BBhI", 2, 3, -128, 900_200)

    p = decode(encode_fault_inject(codes.FAULT_TARGET_TMR_B, 5, reserved=0x1234, seq=18, t_us=504))
    assert (p.packet_type, p.apid, p.seq, p.t_us) == (TC, codes.APID_TC_FAULT_INJECT, 18, 504)
    assert p.payload == struct.pack(">BBH", codes.FAULT_TARGET_TMR_B, 5, 0x1234)

    p = decode(encode_probe_arm(0x3000, 64, seq=19, t_us=505))
    assert (p.packet_type, p.apid, p.seq, p.t_us) == (TC, codes.APID_TC_PROBE_ARM, 19, 505)
    assert p.payload == struct.pack(">HH", 0x3000, 64)

    p = decode(encode_set_inject_mode(True, seq=20, t_us=506))
    assert (p.packet_type, p.apid, p.seq, p.t_us) == (TC, codes.APID_TC_SET_INJECT_MODE, 20, 506)
    assert p.payload == b"\x01"

    p = decode(encode_set_inject_mode(False, seq=21, t_us=507))
    assert p.payload == b"\x00"


def test_tc_encoder_validation() -> None:
    with pytest.raises(ValueError):
        encode_set_load(256, True, 0)
    with pytest.raises(ValueError):
        encode_set_load(0, True, 70000)
    with pytest.raises(ValueError):
        encode_inject_sample(99, 0, 0, 0)
    with pytest.raises(ValueError):
        encode_inject_sample(codes.INJECT_KIND_THERMAL, 0, 40000, 0)
    with pytest.raises(ValueError):
        encode_inject_sample(codes.INJECT_KIND_POWER, 0, -1, 0)


# --------------------------------------------------------------------------- TM decoders (0x210-0x270)
@pytest.mark.parametrize(
    "temp_q7,temp_c",
    [(0, 0.0), (1, 1.0 / 128.0), (-1, -1.0 / 128.0), (-5136, -40.125), (16000, 125.0), (-32768, -256.0)],
)
def test_tm_thermal_signed_q7(temp_q7: int, temp_c: float) -> None:
    raw = _tm(codes.APID_TM_THERMAL, struct.pack(">BBh", 4, codes.THERMAL_FLAG_VALID, temp_q7), seq=9, t_us=42)
    env = decode_fpga_packet(raw)
    assert isinstance(env, Envelope)
    assert env.kind is SourceKind.FPGA
    assert env.replayed is False
    assert env.source_id == "fpga.probe.fpga"
    assert (env.seq, env.t_sample_device_us, env.t_aligned_us) == (9, 42, 42)
    assert env.payload == ThermalReading(node="fpga", temp_c=temp_c)


def test_tm_thermal_flags_and_warnings() -> None:
    flags = codes.THERMAL_FLAG_RANGE_FAIL | codes.THERMAL_FLAG_STUCK
    assert decode_thermal_flags(flags) == ("range_fail", "stuck")
    assert thermal_plausibility_warnings(flags) == ("invalid", "PLAUS_RANGE", "PLAUS_STUCK")
    assert thermal_plausibility_warnings(codes.THERMAL_FLAG_VALID) == ()


@pytest.mark.parametrize(
    "flags,temp_q7,expected_code,expected_sev,expected_wire",
    [
        (0, -15360, "PLAUS_INVALID", Severity.MEDIUM, 0),
        (codes.THERMAL_FLAG_RANGE_FAIL, -15360, "PLAUS_RANGE", Severity.HIGH, codes.EV_PLAUS_RANGE),
        (
            codes.THERMAL_FLAG_VALID | codes.THERMAL_FLAG_RATE_FAIL,
            3200,
            "PLAUS_RATE",
            Severity.MEDIUM,
            codes.EV_PLAUS_RATE,
        ),
        (
            codes.THERMAL_FLAG_VALID | codes.THERMAL_FLAG_STUCK,
            2560,
            "PLAUS_STUCK",
            Severity.MEDIUM,
            codes.EV_PLAUS_STUCK,
        ),
        (
            codes.THERMAL_FLAG_RANGE_FAIL | codes.THERMAL_FLAG_STUCK,
            -15360,
            "PLAUS_RANGE",
            Severity.HIGH,
            codes.EV_PLAUS_RANGE,
        ),
    ],
)
def test_tm_thermal_plausibility_emits_event(
    flags: int,
    temp_q7: int,
    expected_code: str,
    expected_sev: Severity,
    expected_wire: int,
) -> None:
    raw = _tm(codes.APID_TM_THERMAL, struct.pack(">BBh", 4, flags, temp_q7), seq=10, t_us=555)
    env = decode_fpga_packet(raw)
    assert isinstance(env, Envelope)
    assert env.kind is SourceKind.FPGA
    assert env.source_id == "fpga.probe.fpga"
    ev = env.payload
    assert isinstance(ev, Event)
    assert not isinstance(ev, ThermalReading)
    assert ev.code == expected_code
    assert ev.severity is expected_sev
    assert ev.level == "L0"
    assert ev.subsystem == "thermal"
    assert ev.channel == "thermal.fpga"
    assert ev.data["temp_c"] == temp_q7 / 128.0
    assert ev.data["flags"] == flags
    assert ev.data["wire_code"] == expected_wire
    assert ev.data["warnings"] == list(thermal_plausibility_warnings(flags))


def test_tm_power() -> None:
    flags = codes.POWER_FLAG_VALID | codes.POWER_FLAG_OVERCURRENT
    raw = _tm(codes.APID_TM_POWER, struct.pack(">BBH", 2, flags, 12345), seq=3, t_us=1000)
    env = decode_fpga_packet(raw)
    assert isinstance(env, Envelope)
    assert env.kind is SourceKind.FPGA
    assert env.source_id == "fpga.power.heater_1"
    assert env.payload == PowerReading(channel="heater_1", voltage_v=0.0, current_a=0.0, power_w=12.345)
    assert decode_power_flags(flags) == ("valid", "overcurrent")


@pytest.mark.parametrize(
    "ev_code,wire_sev,ch_id,expected_code,expected_sev,expected_level,expected_sub,expected_ch",
    [
        (
            codes.EV_FDIR_LIMIT_YELLOW,
            codes.SEV_YELLOW,
            1,
            "FDIR_LIMIT_YELLOW",
            Severity.MEDIUM,
            "L1",
            "fdir",
            "thermal.battery",
        ),
        (
            codes.EV_FDIR_LIMIT_RED,
            codes.SEV_RED,
            8,
            "FDIR_LIMIT_RED",
            Severity.HIGH,
            "L2",
            "fdir",
            "thermal.panel_pz",
        ),
        (
            codes.EV_FDIR_LIMIT_CRITICAL,
            codes.SEV_RED,
            1,
            "FDIR_LIMIT_RED",
            Severity.CRITICAL,
            "L2",
            "fdir",
            "thermal.battery",
        ),
        (
            codes.EV_FDIR_OVERCURRENT,
            codes.SEV_RED,
            3,
            "FDIR_OVERCURRENT",
            Severity.HIGH,
            "L2",
            "fdir",
            "power.payload",
        ),
        (
            codes.EV_FDIR_HOST_LOST,
            codes.SEV_RED,
            0,
            "FDIR_HOST_LOST",
            Severity.HIGH,
            "L2",
            "fdir",
            "host.heartbeat",
        ),
        (
            codes.EV_PLAUS_RANGE,
            codes.SEV_INFO,
            4,
            "PLAUS_RANGE",
            Severity.INFO,
            "L0",
            "thermal",
            "thermal.fpga",
        ),
        (
            codes.EV_ANOM_CUSUM,
            codes.SEV_YELLOW,
            5,
            "ANOM_CUSUM",
            Severity.MEDIUM,
            "L0",
            "anomaly",
            "thermal.radio",
        ),
        (
            codes.EV_SEU_TMR_MISMATCH,
            codes.SEV_YELLOW,
            2,
            "SEU_TMR_MISMATCH",
            Severity.MEDIUM,
            "L1",
            "seu",
            "fpga.seu.2",
        ),
        (
            codes.EV_SEU_DUP_MISMATCH,
            codes.SEV_YELLOW,
            0,
            "SEU_DUP_MISMATCH",
            Severity.MEDIUM,
            "L1",
            "seu",
            "fpga.seu.0",
        ),
    ],
)
def test_tm_event_mapping(
    ev_code: int,
    wire_sev: int,
    ch_id: int,
    expected_code: str,
    expected_sev: Severity,
    expected_level: str,
    expected_sub: str,
    expected_ch: str,
) -> None:
    raw = _tm(codes.APID_TM_EVENT, struct.pack(">HBBii", ev_code, wire_sev, ch_id, -256, 7680))
    env = decode_fpga_packet(raw)
    assert isinstance(env, Envelope)
    assert env.kind is SourceKind.FPGA
    assert env.source_id == "fpga.supervisor"
    ev = env.payload
    assert isinstance(ev, Event)
    assert ev.code == expected_code
    assert ev.severity is expected_sev
    assert ev.level == expected_level
    assert ev.subsystem == expected_sub
    assert ev.channel == expected_ch
    assert ev.data["value"] == -256
    assert ev.data["limit"] == 7680
    assert ev.data["wire_code"] == ev_code


def test_tm_mode_explicit_mapping_no_proto_offset() -> None:
    expected = [
        (0, Mode.BOOT),
        (1, Mode.NOMINAL),
        (2, Mode.DEGRADED),
        (3, Mode.SAFE),
        (4, Mode.SURVIVAL),
    ]
    for from_c, from_m in expected:
        to_c = (from_c + 1) % 5
        to_m = expected[to_c][1]
        raw = _tm(codes.APID_TM_MODE, struct.pack(">BBH", from_c, to_c, codes.REASON_LIMIT_RED))
        env = decode_fpga_packet(raw)
        assert isinstance(env, Envelope)
        assert env.payload == ModeChange(from_mode=from_m, to_mode=to_m, reason="LIMIT_RED")


def test_tm_hk() -> None:
    flags = codes.HK_FLAG_HEATER_GATE | codes.HK_FLAG_SELF_TEST_OK | codes.HK_FLAG_THERM_LATCH
    payload = struct.pack(">BBBBHHHHI", 1, 0x0F, 0x04, flags, 512, 3, 2, 7, 86_400)
    env = decode_fpga_packet(_tm(codes.APID_TM_HK, payload))
    assert isinstance(env, Envelope)
    assert env.source_id == "fpga.supervisor"
    assert env.payload == Housekeeping(
        params={
            "mode": 2.0,
            "load_mask": 15.0,
            "shed_mask": 4.0,
            "flags": float(flags),
            "heater_duty_q10": 512.0,
            "tmr_mismatch_count": 3.0,
            "dup_mismatch_count": 2.0,
            "rx_crc_errors": 7.0,
            "uptime_s": 86400.0,
        }
    )
    assert decode_hk_flags(flags) == ("heater_gate", "self_test_ok", "therm_latch")


@pytest.mark.parametrize(
    "status,stage",
    [(0, "ACCEPTED"), (1, "COMPLETED"), (2, "REJECTED")],
)
def test_tm_tc_ack(status: int, stage: str) -> None:
    payload = struct.pack(">HHBB", codes.APID_TC_SET_LOAD, 42, status, codes.TC_REASON_LOAD_HOT)
    env = decode_fpga_packet(_tm(codes.APID_TM_TC_ACK, payload))
    assert isinstance(env, Envelope)
    assert env.source_id == "fpga.tc"
    assert isinstance(env.payload, TcReport)
    assert env.payload.tc_id == 42
    assert env.payload.stage == stage
    assert "SET_LOAD" in env.payload.detail
    assert "LOAD_HOT" in env.payload.detail


def test_tm_echo_and_cusum() -> None:
    echo_raw = _tm(codes.APID_TM_ECHO, struct.pack(">BBI", 2, codes.ECHO_FLAG_VALID, 2000))
    echo_env = decode_fpga_packet(echo_raw)
    assert isinstance(echo_env, Envelope)
    assert echo_env.source_id == "fpga.sonar.2"
    assert isinstance(echo_env.payload, Housekeeping)
    assert echo_env.payload.params["echo_us"] == 2000.0
    assert echo_env.payload.params["range_m"] == pytest.approx(0.343)
    assert decode_echo_flags(codes.ECHO_FLAG_NO_ECHO) == ("no_echo",)

    no_echo_env = decode_fpga_packet(_tm(codes.APID_TM_ECHO, struct.pack(">BBI", 1, codes.ECHO_FLAG_NO_ECHO, 999)))
    assert isinstance(no_echo_env, Envelope)
    assert isinstance(no_echo_env.payload, Housekeeping)
    assert no_echo_env.payload.params["range_m"] == 0.0

    cusum_raw = _tm(
        codes.APID_TM_CUSUM,
        struct.pack(">BBhII", 3, codes.CUSUM_FLAG_ALARM_NEG, -192, 10, 450),
    )
    cusum_env = decode_fpga_packet(cusum_raw)
    assert isinstance(cusum_env, Envelope)
    assert cusum_env.source_id == "fpga.cusum.3"
    assert cusum_env.payload == Housekeeping(
        params={
            "channel": 3.0,
            "flags": float(codes.CUSUM_FLAG_ALARM_NEG),
            "residual_q7": -192.0,
            "residual": -1.5,
            "g_pos": 10.0,
            "g_neg": 450.0,
        }
    )
    assert decode_cusum_flags(codes.CUSUM_FLAG_ALARM_NEG) == ("alarm_neg",)


def test_tm_probe_packet() -> None:
    samples = (0x00000001, 0x00011001, 0xDEADBEEF)
    payload = struct.pack(">HH3I", 16, len(samples), *samples)
    raw = _tm(codes.APID_TM_PROBE, payload, seq=5, t_us=777)
    chunk = decode_probe_packet(raw)
    assert chunk == ProbeChunk(index=16, count=3, samples=samples, seq=5, t_us=777)
    assert decode_fpga_packet(raw) == chunk

    empty = decode_probe_packet(_tm(codes.APID_TM_PROBE, struct.pack(">HH", 0, 0)))
    assert empty.samples == ()

    with pytest.raises(PacketError):
        decode_probe_packet(_tm(codes.APID_TM_PROBE, struct.pack(">HHI", 0, 2, 0x1)))


def test_tm_decoder_rejects_invalid_packets() -> None:
    with pytest.raises(PacketError):
        decode_fpga_packet(encode_heartbeat())  # TC packet type != TM
    with pytest.raises(PacketError):
        decode_fpga_packet(_tm(0x219, b""))  # unsupported TM APID
    with pytest.raises(PacketError):
        decode_fpga_packet(_tm(codes.APID_TM_THERMAL, b"\x00\x00"))  # short payload
    with pytest.raises(PacketError):
        decode_fpga_packet(_tm(codes.APID_TM_MODE, struct.pack(">BBH", 0, 9, 0)))  # bad mode
    with pytest.raises(PacketError):
        decode_fpga_packet(_tm(codes.APID_TM_TC_ACK, struct.pack(">HHBB", 0x280, 1, 9, 0)))  # bad status
    with pytest.raises(PacketError):
        decode_fpga_packet(_tm(codes.APID_TM_EVENT, struct.pack(">HBBii", 0x0101, 9, 0, 0, 0)))  # bad sev


# --------------------------------------------------------------------------- streaming & ingest
def test_stream_decoder_with_garbage_and_bad_crc() -> None:
    good1 = _tm(
        codes.APID_TM_THERMAL,
        struct.pack(">BBh", 4, codes.THERMAL_FLAG_VALID | codes.THERMAL_FLAG_RATE_FAIL, 3200),
        seq=1,
        t_us=100,
    )
    corrupt = bytearray(_tm(codes.APID_TM_POWER, struct.pack(">BBH", 0, 1, 500), seq=2, t_us=200))
    corrupt[-1] ^= 0xFF
    good2 = _tm(codes.APID_TM_MODE, struct.pack(">BBH", 0, 1, codes.REASON_SELF_TEST_OK), seq=3, t_us=300)
    stream = b"\xAA\x55\xFF" + good1 + b"\x00" + bytes(corrupt) + b"\xDE\xAD" + good2

    dec = FpgaStreamDecoder()
    items = []
    # Feed byte-by-byte to stress framing boundaries
    for b in stream:
        items.extend(dec.feed(bytes([b])))
    items.extend(dec.flush())

    assert len(items) == 2
    assert isinstance(items[0], Envelope) and isinstance(items[0].payload, Event)
    assert items[0].payload.code == "PLAUS_RATE"
    assert items[0].payload.level == "L0"
    assert items[0].payload.subsystem == "thermal"
    assert items[0].payload.channel == "thermal.fpga"
    assert items[0].payload.data["temp_c"] == 25.0
    assert items[0].payload.data["flags"] == (codes.THERMAL_FLAG_VALID | codes.THERMAL_FLAG_RATE_FAIL)
    assert isinstance(items[1], Envelope) and isinstance(items[1].payload, ModeChange)
    assert dec.packets == 2
    assert dec.crc_errors == 1
    assert dec.dropped_bytes > 0
    assert dec.last_thermal_flags["fpga"] == (codes.THERMAL_FLAG_VALID | codes.THERMAL_FLAG_RATE_FAIL)
    assert len(dec.thermal_warnings) == 1
    assert dec.thermal_warnings[0]["warnings"] == ("PLAUS_RATE",)


def test_stream_ingest_probe_buffer_and_modes() -> None:
    tm1 = _tm(codes.APID_TM_POWER, struct.pack(">BBH", 3, 1, 1500), seq=0, t_us=10)
    s0 = (1 << 0) | (1 << 3)  # mode=1, heater_gate=1
    s1 = s0 | (1 << 6)        # fi_active=1 (trigger mask 0x0040)
    s2 = s0 | (1 << 4)        # tmr_mismatch=1 (trigger mask 0x0010)
    s3 = s0                   # recovered
    p0 = _tm(codes.APID_TM_PROBE, struct.pack(">HH2I", 0, 2, s0, s1), seq=1, t_us=20)
    p1 = _tm(codes.APID_TM_PROBE, struct.pack(">HH2I", 2, 2, s2, s3), seq=2, t_us=30)
    raw = tm1 + p0 + p1

    # Sync iterable
    ingest = FpgaStreamIngest()
    envs = ingest.ingest_iterable([raw[:7], raw[7:25], raw[25:]])
    assert len(envs) == 1
    assert len(ingest.poll()) == 1
    assert ingest.poll() == []
    assert ingest.probe_samples() == [s0, s1, s2, s3]
    assert ingest.stats()["probe_chunks"] == 2
    assert ingest.stats()["probe_samples"] == 4

    vcd_text = ingest.probe_vcd(timescale="1us", period=10)
    parsed = parse_vcd(vcd_text)
    assert parsed["timescale"] == "1us"
    assert parsed["end_time"] == 30
    assert parsed["events"] == [
        {"t": 10, "label": "Fault injected"},
        {"t": 20, "label": "SEU mismatch"},
    ]

    # File-like stream
    ingest2 = FpgaStreamIngest()
    assert len(ingest2.ingest_stream(io.BytesIO(raw), chunk_size=5)) == 1
    assert ingest2.probe_samples() == [s0, s1, s2, s3]

    # Async iterable
    async def _gen():
        for i in range(0, len(raw), 9):
            yield raw[i : i + 9]

    ingest3 = FpgaStreamIngest()
    assert len(asyncio.run(ingest3.ingest_async(_gen()))) == 1
    assert ingest3.probe_samples() == [s0, s1, s2, s3]


# --------------------------------------------------------------------------- VCD writer + parser
def test_vcd_roundtrip_and_auto_events(tmp_path: Path) -> None:
    signals = (
        ProbeSignal("tmr_a", 0, 8, scope="top.u_tmr"),
        ProbeSignal("tmr_mismatch", 8, 1, scope="top.u_tmr"),
        ProbeSignal("fault_inject", 9, 1, scope="top.u_fi"),
    )
    samples = [
        0x01,                 # t=0: tmr_a=00000001, mismatch=0, fault_inject=0
        0x01 | (1 << 9),      # t=10: fault_inject -> 1
        0x05 | (1 << 8),      # t=20: tmr_a=00000101, mismatch -> 1, fault_inject -> 0
        0x01,                 # t=30: restored
        0x01,                 # t=40: unchanged (preserves end_time=40)
    ]
    vcd_text = probe_samples_to_vcd(samples, signals=signals, timescale="1ns", period=10)
    vcd_path = tmp_path / "test_seu.vcd"
    vcd_path.write_text(vcd_text, encoding="utf-8")

    parsed = parse_vcd(vcd_path)
    assert parsed["timescale"] == "1ns"
    assert parsed["end_time"] == 40
    by_name = {s["name"]: s for s in parsed["signals"]}
    assert by_name["tmr_a"]["scope"] == "top.u_tmr"
    assert by_name["tmr_a"]["width"] == 8
    assert by_name["tmr_a"]["changes"] == [
        [0, "00000001"],
        [20, "00000101"],
        [30, "00000001"],
    ]
    assert by_name["fault_inject"]["scope"] == "top.u_fi"
    assert parsed["events"] == [
        {"t": 10, "label": "Fault injected"},
        {"t": 20, "label": "SEU mismatch"},
    ]

    # Confirm DEFAULT_PROBE_SIGNALS matches canonical contiguous 32-bit layout
    expected_layout = (
        ("mode", 0, 3),
        ("heater_gate", 3, 1),
        ("tmr_mismatch", 4, 1),
        ("dup_mismatch", 5, 1),
        ("fi_active", 6, 1),
        ("inject_mode", 7, 1),
        ("tmr_state_a", 8, 8),
        ("tmr_state_b", 16, 8),
        ("tmr_state_c", 24, 8),
    )
    assert tuple((s.name, s.lsb, s.width) for s in DEFAULT_PROBE_SIGNALS) == expected_layout
    used_bits: set[int] = set()
    for sig in DEFAULT_PROBE_SIGNALS:
        for b in range(sig.lsb, sig.lsb + sig.width):
            assert 0 <= b < 32 and b not in used_bits
            used_bits.add(b)
    assert used_bits == set(range(32))

    # Round-trip canonical DEFAULT_PROBE_SIGNALS sample words
    base = 0b001 | (1 << 3) | (1 << 7) | (0x1B << 8) | (0x1B << 16) | (0x1B << 24)
    canon_samples = [
        base,
        base | (1 << 6),                                  # t=10: fi_active=1
        (base & ~(0xFF << 8)) | (0x1A << 8) | (1 << 4),  # t=20: tmr_state_a=0x1A, tmr_mismatch=1
        base | (1 << 5),                                  # t=30: dup_mismatch=1
        base,                                             # t=40: recovered
    ]
    canon_parsed = parse_vcd(probe_samples_to_vcd(canon_samples, timescale="1us", period=10))
    canon_by_name = {s["name"]: s for s in canon_parsed["signals"]}
    assert canon_parsed["end_time"] == 40
    assert canon_by_name["mode"]["changes"] == [[0, "001"]]
    assert canon_by_name["heater_gate"]["changes"] == [[0, "1"]]
    assert canon_by_name["inject_mode"]["changes"] == [[0, "1"]]
    assert canon_by_name["tmr_state_a"]["changes"] == [[0, "00011011"], [20, "00011010"], [30, "00011011"]]
    assert canon_by_name["tmr_state_b"]["changes"] == [[0, "00011011"]]
    assert canon_by_name["tmr_state_c"]["changes"] == [[0, "00011011"]]
    assert canon_parsed["events"] == [
        {"t": 10, "label": "Fault injected"},
        {"t": 20, "label": "SEU mismatch"},
        {"t": 30, "label": "SEU mismatch"},
    ]


def test_vcd_parser_edge_cases_and_limits() -> None:
    raw_vcd = """$comment
Multi-line comment $end
$timescale
  1 ns
$end
$scope module top $end
$scope module u_tmr $end
$var reg 8 a tmr_a [7:0] $end
$var wire 1 b fi_tmr $end
$var wire 1 c extra $end
$upscope $end
$upscope $end
$enddefinitions $end
#0
$dumpvars bx a 0b 0c $end
#5
b1 a
1b
#10
b10 a
0b
#15
b11 a
1b
"""
    parsed = parse_vcd(raw_vcd, max_signals=2, max_points=2)
    assert parsed["timescale"] == "1ns"
    assert parsed["end_time"] == 15
    assert [s["name"] for s in parsed["signals"]] == ["tmr_a", "fi_tmr"]
    assert parsed["signals"][0]["changes"][0] == [0, "xxxxxxxx"]
    assert parsed["signals"][0]["changes"][-1] == [15, "00000011"]
    assert len(parsed["signals"][0]["changes"]) == 2
    assert parsed["events"] == [
        {"t": 5, "label": "Fault injected"},
        {"t": 15, "label": "Fault injected"},
    ]


# --------------------------------------------------------------------------- API endpoints
def test_api_fpga_vcd_and_utilization_endpoints(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(app_mod, "REPO_ROOT", tmp_path)
    app = app_mod.create_app(autostart=None, record=False, run_background=False)
    with TestClient(app) as client:
        # Missing default files return HTTP 200 with available=False in VcdData schema
        r = client.get("/api/fpga/vcd")
        assert r.status_code == 200
        assert r.json() == {
            "available": False,
            "timescale": "1ns",
            "tMin": 0,
            "tMax": 0,
            "signals": [],
            "seuMarkers": [],
        }
        r = client.get("/api/fpga/utilization")
        assert r.status_code == 200
        assert r.json() == {"available": False}

        # Populate valid VCD in recordings/ using canonical probe bit positions
        rec_dir = tmp_path / "recordings"
        rec_dir.mkdir(parents=True)
        vcd_text = probe_samples_to_vcd([0, 1 << 6, 1 << 4, 0], timescale="1ns", period=10)
        (rec_dir / "fpga_seu_masking.vcd").write_text(vcd_text, encoding="utf-8")

        r = client.get("/api/fpga/vcd")
        assert r.status_code == 200
        body = r.json()
        assert set(body) == {"available", "source", "timescale", "tMin", "tMax", "signals", "seuMarkers"}
        assert body["available"] is True
        assert body["source"] == "recordings/fpga_seu_masking.vcd"
        assert body["timescale"] == "1ns"
        assert body["tMin"] == 0
        assert body["tMax"] == 30
        assert len(body["signals"]) == len(DEFAULT_PROBE_SIGNALS)
        for sig in body["signals"]:
            assert set(sig) == {"id", "name", "scope", "width", "events"}
            assert isinstance(sig["events"], list) and sig["events"]
            for ev in sig["events"]:
                assert set(ev) == {"t", "value"}
        assert body["seuMarkers"] == [
            {"t": 10, "label": "Fault injected"},
            {"t": 20, "label": "SEU mismatch"},
        ]

        # Explicit valid path inside fpga/
        fpga_vcd = tmp_path / "fpga" / "wave.vcd"
        fpga_vcd.parent.mkdir(parents=True)
        fpga_vcd.write_text(vcd_text, encoding="utf-8")
        r_explicit = client.get("/api/fpga/vcd", params={"path": "fpga/wave.vcd"}).json()
        assert r_explicit["available"] is True
        assert r_explicit["source"] == "fpga/wave.vcd"

        # Path traversal and absolute outside-root rejections
        outside = tmp_path / "secret.vcd"
        outside.write_text(vcd_text, encoding="utf-8")
        symlink = rec_dir / "escape.vcd"
        symlink.symlink_to(outside)
        for bad_path in (
            "../secret.vcd",
            "recordings/../secret.vcd",
            "../../etc/passwd",
            str(outside),
            "recordings/escape.vcd",
            "recordings/bad\x00.vcd",
        ):
            assert client.get("/api/fpga/vcd", params={"path": bad_path}).status_code == 400


def test_api_fpga_utilization_real_report() -> None:
    report_path = REPO_ROOT / "fpga" / "reports" / "utilization.json"
    raw = json.loads(report_path.read_text(encoding="utf-8"))
    app = app_mod.create_app(autostart=None, record=False, run_background=False)
    with TestClient(app) as client:
        r = client.get("/api/fpga/utilization")
        assert r.status_code == 200
        body = r.json()
        assert body["available"] is True
        assert body["board"] == raw["board"]
        assert body["target"] == raw["device"]
        assert isinstance(body["fmax_mhz"], float)
        assert body["fmax_mhz"] == pytest.approx(raw["Fmax_mhz"])
        assert body["target_mhz"] == pytest.approx(raw["target_mhz"])
        assert body["timing_met"] is raw["timing_met"]
        assert body["threshold_pct"] == pytest.approx(raw["adr0005_threshold_pct"])
        assert body["ecp5_fallback"] is True
        assert body["tmr_preserved_ffs"] == raw["tmr_preserved_ffs"]
        res = body["resources"]
        assert set(res) == {"luts", "ffs", "ebr", "dsp", "spram"}
        assert res["luts"]["used"] == raw["ICESTORM_LC"]
        assert res["luts"]["available"] == raw["ICESTORM_LC_total"]
        assert res["luts"]["pct"] == pytest.approx(raw["ICESTORM_LC_pct"])
        assert res["luts"]["pct"] > 70.0
        assert res["ffs"]["used"] == raw["SB_DFF"]
        assert res["ebr"]["used"] == raw["SB_RAM40_4K"]
        assert res["ebr"]["available"] == raw["SB_RAM40_4K_total"]
        assert res["dsp"]["used"] == raw["SB_MAC16"]
        assert res["dsp"]["available"] == raw["SB_MAC16_total"]
        assert res["spram"]["used"] == raw["SB_SPRAM256KA"]
        assert res["spram"]["available"] == raw["SB_SPRAM256KA_total"]
        assert body["sb_lut4"] == raw["SB_LUT4"]


# --------------------------------------------------------------------------- ZV-FDIR-003
def test_ZV_FDIR_003_tmr_single_bit_flip_masked(tmp_path: Path) -> None:
    """ZV-FDIR-003: Single injected bit flip in a TMR-protected path does not change outputs.

    Verifies via Icarus cocotb simulation (``fpga/tb/test_seu.py``: ``test_tmr_voter`` and
    ``test_tmr_reg_scrub``) and SymbiYosys formal proof (``fpga/formal/tmr_voter.sby``).
    """
    has_iverilog = shutil.which("iverilog") is not None
    has_sby = shutil.which("sby") is not None
    if not has_iverilog and not has_sby:
        pytest.skip("neither iverilog nor sby is installed")

    if has_iverilog:
        pytest.importorskip("cocotb")
        res = subprocess.run(
            [
                sys.executable,
                "-m",
                "pytest",
                str(REPO_ROOT / "fpga" / "tb" / "test_seu.py"),
                "-k",
                "(test_tmr_voter or test_tmr_reg_scrub) and icarus",
                "-q",
            ],
            cwd=str(REPO_ROOT / "core"),
            capture_output=True,
            text=True,
            check=False,
        )
        assert res.returncode == 0, f"cocotb TMR test failed:\n{res.stdout}\n{res.stderr}"

    if has_sby:
        prefix = tmp_path / "tmr_voter"
        res = subprocess.run(
            [
                "sby",
                "--prefix",
                str(prefix),
                "-f",
                str(REPO_ROOT / "fpga" / "formal" / "tmr_voter.sby"),
            ],
            cwd=str(REPO_ROOT / "fpga" / "formal"),
            capture_output=True,
            text=True,
            check=False,
        )
        assert res.returncode == 0, f"sby formal proof failed:\n{res.stdout}\n{res.stderr}"
