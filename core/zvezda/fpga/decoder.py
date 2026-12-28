"""FPGA CCSDS Space Packet codec and stream decoder.

Implements the fixed big-endian TM/TC payload formats defined in ``fpga/CONTRACTS.md``
on top of :mod:`zvezda.ccsds.packet` and :mod:`zvezda.fpga.codes`.

TM APIDs (``packet_type = 0``): ``0x210``–``0x270`` -> :class:`~zvezda.messages.Envelope`
with ``kind=SourceKind.FPGA`` (or :class:`ProbeChunk` for ``0x270 PROBE``).
TC APIDs (``packet_type = 1``): ``0x280``–``0x287`` -> encoded CCSDS Space Packet bytes.
"""
from __future__ import annotations

import functools
import struct
from collections import deque
from dataclasses import dataclass
from typing import Any

import yaml

from zvezda.ccsds.packet import TC, TM, Packet, PacketError, PacketFramer, decode, encode
from zvezda.fpga import codes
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

LAB_RIG_YAML = REPO_ROOT / "config" / "thermal" / "lab_rig.yaml"

TEMP_SCALE_Q7 = 128.0
POWER_SCALE_MW = 1000.0
HEATER_DUTY_SCALE_Q10 = 1024.0
SPEED_OF_SOUND_M_S = 343.0

# Fixed big-endian TM payload structs (fpga/CONTRACTS.md)
_TM_THERMAL = struct.Struct(">BBh")
_TM_POWER = struct.Struct(">BBH")
_TM_EVENT = struct.Struct(">HBBii")
_TM_MODE = struct.Struct(">BBH")
_TM_HK = struct.Struct(">BBBBHHHHI")
_TM_TC_ACK = struct.Struct(">HHBB")
_TM_ECHO = struct.Struct(">BBI")
_TM_CUSUM = struct.Struct(">BBhII")
_TM_PROBE_HDR = struct.Struct(">HH")

# Fixed big-endian TC payload structs (fpga/CONTRACTS.md)
_TC_SET_LOAD = struct.Struct(">BBH")
_TC_INJECT_SIGNED = struct.Struct(">BBhI")
_TC_INJECT_UNSIGNED = struct.Struct(">BBHI")
_TC_FAULT_INJECT = struct.Struct(">BBH")
_TC_PROBE_ARM = struct.Struct(">HH")
_TC_SET_INJECT_MODE = struct.Struct(">B")
_TC_LIDAR_SECTORS = struct.Struct(">HHHB")

_SEVERITY_MAP: dict[int, Severity] = {
    codes.SEV_INFO: Severity.INFO,
    codes.SEV_YELLOW: Severity.MEDIUM,
    codes.SEV_RED: Severity.HIGH,
}

_THERMAL_FLAG_BITS: tuple[tuple[int, str], ...] = (
    (codes.THERMAL_FLAG_VALID, "valid"),
    (codes.THERMAL_FLAG_RANGE_FAIL, "range_fail"),
    (codes.THERMAL_FLAG_RATE_FAIL, "rate_fail"),
    (codes.THERMAL_FLAG_STUCK, "stuck"),
)

_POWER_FLAG_BITS: tuple[tuple[int, str], ...] = (
    (codes.POWER_FLAG_VALID, "valid"),
    (codes.POWER_FLAG_OVERCURRENT, "overcurrent"),
    (codes.POWER_FLAG_FAULTED, "faulted"),
    (codes.POWER_FLAG_SHED, "shed"),
    (codes.POWER_FLAG_PROTECTED, "protected"),
)

_HK_FLAG_BITS: tuple[tuple[int, str], ...] = (
    (codes.HK_FLAG_HOST_LOST, "host_lost"),
    (codes.HK_FLAG_INJECT_MODE, "inject_mode"),
    (codes.HK_FLAG_HEATER_GATE, "heater_gate"),
    (codes.HK_FLAG_SELF_TEST_OK, "self_test_ok"),
    (codes.HK_FLAG_FAULT_INJ_EN, "fault_inj_en"),
    (codes.HK_FLAG_THERM_LATCH, "therm_latch"),
    (codes.HK_FLAG_SENSOR_BLIND, "sensor_blind"),
)

_ECHO_FLAG_BITS: tuple[tuple[int, str], ...] = (
    (codes.ECHO_FLAG_VALID, "valid"),
    (codes.ECHO_FLAG_NO_ECHO, "no_echo"),
    (codes.ECHO_FLAG_TOO_LONG, "too_long"),
    (codes.ECHO_FLAG_STUCK_HIGH, "stuck_high"),
)

_CUSUM_FLAG_BITS: tuple[tuple[int, str], ...] = (
    (codes.CUSUM_FLAG_ALARM_POS, "alarm_pos"),
    (codes.CUSUM_FLAG_ALARM_NEG, "alarm_neg"),
)

_THERMAL_EVENT_CODES = frozenset({
    codes.EV_FDIR_LIMIT_YELLOW,
    codes.EV_FDIR_LIMIT_RED,
    codes.EV_FDIR_LIMIT_CRITICAL,
    codes.EV_FDIR_SENSOR_BLIND,
    codes.EV_PLAUS_RANGE,
    codes.EV_PLAUS_RATE,
    codes.EV_PLAUS_STUCK,
    codes.EV_PLAUS_SEQ_GAP,
    codes.EV_ANOM_CUSUM,
    codes.EV_ANOM_EWMA,
})

_POWER_EVENT_CODES = frozenset({
    codes.EV_FDIR_OVERCURRENT,
    codes.EV_FDIR_LOAD_SHED,
    codes.EV_FDIR_CMD_BLOCKED,
})

_L1_EVENT_CODES = frozenset({
    codes.EV_FDIR_LIMIT_YELLOW,
    codes.EV_FDIR_ISOLATE,
    codes.EV_FDIR_SENSOR_BLIND,
    codes.EV_SEU_TMR_MISMATCH,
    codes.EV_SEU_DUP_MISMATCH,
})

_SEU_EVENT_CODES = frozenset({
    codes.EV_SEU_TMR_MISMATCH,
    codes.EV_SEU_DUP_MISMATCH,
})

_PLAUS_EVENT_MAP: tuple[tuple[int, int, str], ...] = (
    (codes.THERMAL_FLAG_RANGE_FAIL, codes.EV_PLAUS_RANGE, "PLAUS_RANGE"),
    (codes.THERMAL_FLAG_RATE_FAIL, codes.EV_PLAUS_RATE, "PLAUS_RATE"),
    (codes.THERMAL_FLAG_STUCK, codes.EV_PLAUS_STUCK, "PLAUS_STUCK"),
)

_TM_APIDS = frozenset(codes.TM_APID_NAMES)


@dataclass(frozen=True)
class ProbeChunk:
    """Decoded ``0x270 PROBE`` logic-probe dump chunk."""

    index: int
    count: int
    samples: tuple[int, ...]
    seq: int = 0
    t_us: int = 0


@functools.lru_cache(maxsize=1)
def _load_rig_names() -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Return ``(node_ids, group_ids)`` matching ``tools/gen_fpga_config.py`` ordering."""
    data = yaml.safe_load(LAB_RIG_YAML.read_text(encoding="utf-8")) or {}
    nodes = tuple(str(n["id"]) for n in data.get("nodes", ()) if "limit_c" in n)
    groups = tuple(sorted(str(g) for g in (data.get("power", {}).get("groups", {}) or {})))
    return nodes, groups


def resolve_node_name(node_id: int) -> str:
    """Map an FPGA thermal ``node_id`` (0..N-1) to its ``lab_rig.yaml`` node name."""
    nodes, _ = _load_rig_names()
    if 0 <= node_id < len(nodes):
        return nodes[node_id]
    return f"node_{node_id}"


def resolve_group_name(group_id: int) -> str:
    """Map an FPGA power ``group_id`` (0..G-1, sorted alphabetically) to its group name."""
    _, groups = _load_rig_names()
    if 0 <= group_id < len(groups):
        return groups[group_id]
    return f"group_{group_id}"


def _decode_bits(flags: int, table: tuple[tuple[int, str], ...]) -> tuple[str, ...]:
    return tuple(name for bit, name in table if flags & bit)


def decode_thermal_flags(flags: int) -> tuple[str, ...]:
    """Decode ``0x210 THERMAL`` flag bits into human-readable names."""
    return _decode_bits(flags, _THERMAL_FLAG_BITS)


def decode_power_flags(flags: int) -> tuple[str, ...]:
    """Decode ``0x211 POWER`` flag bits into human-readable names."""
    return _decode_bits(flags, _POWER_FLAG_BITS)


def decode_hk_flags(flags: int) -> tuple[str, ...]:
    """Decode ``0x230 HK`` flag bits into human-readable names."""
    return _decode_bits(flags, _HK_FLAG_BITS)


def decode_echo_flags(flags: int) -> tuple[str, ...]:
    """Decode ``0x260 ECHO`` flag bits into human-readable names."""
    return _decode_bits(flags, _ECHO_FLAG_BITS)


def decode_cusum_flags(flags: int) -> tuple[str, ...]:
    """Decode ``0x261 CUSUM`` flag bits into human-readable names."""
    return _decode_bits(flags, _CUSUM_FLAG_BITS)


def thermal_plausibility_warnings(flags: int) -> tuple[str, ...]:
    """Return active plausibility warning labels for a ``0x210 THERMAL`` flags byte."""
    warnings: list[str] = []
    if not (flags & codes.THERMAL_FLAG_VALID):
        warnings.append("invalid")
    for bit, _ev_code, name in _PLAUS_EVENT_MAP:
        if flags & bit:
            warnings.append(name)
    return tuple(warnings)


def power_flag_warnings(flags: int) -> tuple[str, ...]:
    """Return active warning labels for a ``0x211 POWER`` flags byte."""
    warnings: list[str] = []
    if not (flags & codes.POWER_FLAG_VALID):
        warnings.append("invalid")
    if flags & codes.POWER_FLAG_OVERCURRENT:
        warnings.append("OVERCURRENT")
    if flags & codes.POWER_FLAG_FAULTED:
        warnings.append("FAULTED")
    return tuple(warnings)


def decode_thermal_payload(payload: bytes) -> tuple[int, int, int, float]:
    """Unpack a ``0x210 THERMAL`` payload into ``(node_id, flags, temp_q7, temp_c)``."""
    if len(payload) != _TM_THERMAL.size:
        raise PacketError(f"THERMAL payload must be {_TM_THERMAL.size} bytes, got {len(payload)}")
    node_id, flags, temp_q7 = _TM_THERMAL.unpack(payload)
    return node_id, flags, temp_q7, temp_q7 / TEMP_SCALE_Q7


# --------------------------------------------------------------------------- TC encoders
def _check_u8(name: str, value: int) -> int:
    iv = int(value)
    if not 0 <= iv <= 0xFF:
        raise ValueError(f"{name} out of u8 range: {value}")
    return iv


def _check_u16(name: str, value: int) -> int:
    iv = int(value)
    if not 0 <= iv <= 0xFFFF:
        raise ValueError(f"{name} out of u16 range: {value}")
    return iv


def _check_i16(name: str, value: int) -> int:
    iv = int(value)
    if not -32768 <= iv <= 32767:
        raise ValueError(f"{name} out of i16 range: {value}")
    return iv


def _check_u32(name: str, value: int) -> int:
    iv = int(value)
    if not 0 <= iv <= 0xFFFFFFFF:
        raise ValueError(f"{name} out of u32 range: {value}")
    return iv


def encode_set_load(
    group_id: int,
    authorised: bool | int,
    power_mw: int,
    *,
    seq: int = 0,
    t_us: int = 0,
) -> bytes:
    """Encode a ``0x280 SET_LOAD`` telecommand packet."""
    auth_b = 1 if authorised else 0
    payload = _TC_SET_LOAD.pack(_check_u8("group_id", group_id), auth_b, _check_u16("power_mw", power_mw))
    return encode(codes.APID_TC_SET_LOAD, seq, t_us, payload, packet_type=TC)


def encode_heartbeat(*, seq: int = 0, t_us: int = 0) -> bytes:
    """Encode a ``0x281 HEARTBEAT`` telecommand packet."""
    return encode(codes.APID_TC_HEARTBEAT, seq, t_us, b"", packet_type=TC)


def encode_mode_recover(*, seq: int = 0, t_us: int = 0) -> bytes:
    """Encode a ``0x282 MODE_RECOVER`` telecommand packet."""
    return encode(codes.APID_TC_MODE_RECOVER, seq, t_us, b"", packet_type=TC)


def encode_inject_sample(
    kind: int,
    sample_id: int,
    value: int,
    sample_t_us: int,
    *,
    seq: int = 0,
    t_us: int | None = None,
) -> bytes:
    """Encode a ``0x283 INJECT_SAMPLE`` telecommand packet.

    ``value`` is signed ``i16`` for ``kind`` 0 (thermal) and 2 (residual), and unsigned
    ``u16`` for ``kind`` 1 (power). If ``t_us`` is omitted, the CCSDS header timestamp
    defaults to ``sample_t_us``.
    """
    kind_u8 = _check_u8("kind", kind)
    id_u8 = _check_u8("sample_id", sample_id)
    ts_u32 = _check_u32("sample_t_us", sample_t_us)
    if kind_u8 in (codes.INJECT_KIND_THERMAL, codes.INJECT_KIND_RESIDUAL):
        payload = _TC_INJECT_SIGNED.pack(kind_u8, id_u8, _check_i16("value", value), ts_u32)
    elif kind_u8 == codes.INJECT_KIND_POWER:
        payload = _TC_INJECT_UNSIGNED.pack(kind_u8, id_u8, _check_u16("value", value), ts_u32)
    else:
        raise ValueError(f"unknown INJECT_SAMPLE kind: {kind}")
    hdr_t_us = ts_u32 if t_us is None else t_us
    return encode(codes.APID_TC_INJECT_SAMPLE, seq, hdr_t_us, payload, packet_type=TC)


def encode_fault_inject(
    target: int,
    bit: int,
    reserved: int = 0,
    *,
    seq: int = 0,
    t_us: int = 0,
) -> bytes:
    """Encode a ``0x284 FAULT_INJECT`` telecommand packet."""
    payload = _TC_FAULT_INJECT.pack(
        _check_u8("target", target),
        _check_u8("bit", bit),
        _check_u16("reserved", reserved),
    )
    return encode(codes.APID_TC_FAULT_INJECT, seq, t_us, payload, packet_type=TC)


def encode_probe_arm(
    trigger_mask: int,
    pre_samples: int,
    *,
    seq: int = 0,
    t_us: int = 0,
) -> bytes:
    """Encode a ``0x285 PROBE_ARM`` telecommand packet."""
    payload = _TC_PROBE_ARM.pack(
        _check_u16("trigger_mask", trigger_mask),
        _check_u16("pre_samples", pre_samples),
    )
    return encode(codes.APID_TC_PROBE_ARM, seq, t_us, payload, packet_type=TC)


def encode_set_inject_mode(on: bool | int, *, seq: int = 0, t_us: int = 0) -> bytes:
    """Encode a ``0x286 SET_INJECT_MODE`` telecommand packet."""
    payload = _TC_SET_INJECT_MODE.pack(1 if on else 0)
    return encode(codes.APID_TC_SET_INJECT_MODE, seq, t_us, payload, packet_type=TC)


def encode_lidar_sectors(
    left_mm: int,
    front_mm: int,
    right_mm: int,
    valid_mask: int,
    *,
    seq: int = 0,
    t_us: int = 0,
) -> bytes:
    """Encode a ``0x287 LIDAR_SECTORS`` telecommand packet."""
    mask = _check_u8("valid_mask", valid_mask)
    if mask & ~0x07:
        raise ValueError(f"valid_mask must only use bits [2:0], got 0x{mask:02X}")
    payload = _TC_LIDAR_SECTORS.pack(
        _check_u16("left_mm", left_mm),
        _check_u16("front_mm", front_mm),
        _check_u16("right_mm", right_mm),
        mask,
    )
    return encode(codes.APID_TC_LIDAR_SECTORS, seq, t_us, payload, packet_type=TC)


# --------------------------------------------------------------------------- TM decoders
def _make_envelope(pkt: Packet, source_id: str, payload: Any) -> Envelope:
    return Envelope(
        source_id=source_id,
        kind=SourceKind.FPGA,
        seq=pkt.seq,
        t_aligned_us=pkt.t_us,
        t_sample_device_us=pkt.t_us,
        payload=payload,
    )


def _require_len(name: str, payload: bytes, expected: int) -> None:
    if len(payload) != expected:
        raise PacketError(f"{name} payload must be {expected} bytes, got {len(payload)}")


def _event_level(code: int, wire_sev: int) -> str:
    if 0x0200 <= code <= 0x03FF:
        return "L0"
    if code in _L1_EVENT_CODES:
        return "L1"
    if 0x0100 <= code <= 0x01FF:
        return "L2"
    if wire_sev == codes.SEV_INFO:
        return "L0"
    if wire_sev == codes.SEV_YELLOW:
        return "L1"
    return "L2"


def _event_subsystem(code: int) -> str:
    if 0x0200 <= code <= 0x02FF:
        return "thermal"
    if 0x0300 <= code <= 0x03FF:
        return "anomaly"
    if code in _SEU_EVENT_CODES:
        return "seu"
    return "fdir"


def _event_channel(code: int, channel_id: int) -> str:
    if code == codes.EV_FDIR_HOST_LOST:
        return "host.heartbeat"
    if code in _THERMAL_EVENT_CODES:
        return f"thermal.{resolve_node_name(channel_id)}"
    if code in _POWER_EVENT_CODES:
        return f"power.{resolve_group_name(channel_id)}"
    if code in _SEU_EVENT_CODES:
        return f"fpga.seu.{channel_id}"
    return f"ch.{channel_id}" if channel_id else ""


def decode_probe_packet(data: bytes | Packet) -> ProbeChunk:
    """Decode a ``0x270 PROBE`` TM packet into a :class:`ProbeChunk`."""
    pkt = decode(data) if isinstance(data, (bytes, bytearray, memoryview)) else data
    if pkt.packet_type != TM:
        raise PacketError(f"expected TM packet (type=0), got type={pkt.packet_type}")
    if pkt.apid != codes.APID_TM_PROBE:
        raise PacketError(f"expected PROBE APID 0x{codes.APID_TM_PROBE:03X}, got 0x{pkt.apid:03X}")
    if len(pkt.payload) < _TM_PROBE_HDR.size:
        raise PacketError(f"PROBE payload shorter than {_TM_PROBE_HDR.size}-byte header")
    index, count = _TM_PROBE_HDR.unpack_from(pkt.payload)
    expected = _TM_PROBE_HDR.size + 4 * count
    if len(pkt.payload) != expected:
        raise PacketError(f"PROBE payload length mismatch: expected {expected} bytes, got {len(pkt.payload)}")
    samples = struct.unpack_from(f">{count}I", pkt.payload, _TM_PROBE_HDR.size) if count else ()
    return ProbeChunk(index=index, count=count, samples=samples, seq=pkt.seq, t_us=pkt.t_us)


def _thermal_plaus_event(node_id: int, node: str, flags: int, temp_q7: int, temp_c: float) -> Event:
    warnings = thermal_plausibility_warnings(flags)
    ev_code = 0
    code_name = "PLAUS_INVALID"
    severity = Severity.MEDIUM
    for bit, mapped_code, mapped_name in _PLAUS_EVENT_MAP:
        if flags & bit:
            ev_code = mapped_code
            code_name = mapped_name
            severity = Severity.HIGH if bit == codes.THERMAL_FLAG_RANGE_FAIL else Severity.MEDIUM
            break
    return Event(
        code=code_name,
        severity=severity,
        subsystem="thermal",
        channel=f"thermal.{node}",
        message=f"{code_name} ch=thermal.{node} temp_c={temp_c:.3f} flags=0x{flags:02X}",
        level="L0",
        data={
            "node": node,
            "node_id": node_id,
            "temp_c": temp_c,
            "temp_q7": temp_q7,
            "flags": flags,
            "flag_names": list(decode_thermal_flags(flags)),
            "warnings": list(warnings),
            "wire_code": ev_code,
        },
    )


def packet_to_fpga_item(pkt: Packet) -> Envelope | ProbeChunk:
    """Decode a validated CCSDS TM :class:`Packet` from the FPGA.

    Returns an :class:`~zvezda.messages.Envelope` with ``kind=SourceKind.FPGA`` for all
    telemetry APIDs ``0x210``–``0x261``, or a :class:`ProbeChunk` for ``0x270 PROBE``.
    For ``0x210 THERMAL`` packets whose ``VALID`` bit is 0 or that carry any fault flag
    (``RANGE_FAIL``, ``RATE_FAIL``, ``STUCK``), emits an L0 ``PLAUS_*`` :class:`Event`
    instead of a raw :class:`ThermalReading` so downstream stages never ingest bad data.
    """
    if pkt.packet_type != TM:
        raise PacketError(f"expected TM packet (type=0), got type={pkt.packet_type}")

    apid = pkt.apid
    payload = pkt.payload

    if apid == codes.APID_TM_THERMAL:
        node_id, flags, temp_q7, temp_c = decode_thermal_payload(payload)
        node = resolve_node_name(node_id)
        if thermal_plausibility_warnings(flags):
            ev = _thermal_plaus_event(node_id, node, flags, temp_q7, temp_c)
            return _make_envelope(pkt, f"fpga.probe.{node}", ev)
        return _make_envelope(pkt, f"fpga.probe.{node}", ThermalReading(node=node, temp_c=temp_c))

    if apid == codes.APID_TM_POWER:
        _require_len("POWER", payload, _TM_POWER.size)
        group_id, flags, power_mw = _TM_POWER.unpack(payload)
        group = resolve_group_name(group_id)
        power_w = power_mw / POWER_SCALE_MW
        if not (flags & codes.POWER_FLAG_VALID):
            warnings = power_flag_warnings(flags)
            ev = Event(
                code="PLAUS_INVALID",
                severity=Severity.MEDIUM,
                subsystem="power",
                channel=f"power.{group}",
                message=f"PLAUS_INVALID ch=power.{group} power_w={power_w:.3f} flags=0x{flags:02X}",
                level="L0",
                data={
                    "group": group,
                    "group_id": group_id,
                    "power_mw": power_mw,
                    "power_w": power_w,
                    "flags": flags,
                    "flag_names": list(decode_power_flags(flags)),
                    "warnings": list(warnings),
                },
            )
            return _make_envelope(pkt, f"fpga.power.{group}", ev)
        return _make_envelope(
            pkt,
            f"fpga.power.{group}",
            PowerReading(channel=group, voltage_v=0.0, current_a=0.0, power_w=power_w),
        )

    if apid == codes.APID_TM_EVENT:
        _require_len("EVENT", payload, _TM_EVENT.size)
        code, wire_sev, channel_id, value, limit = _TM_EVENT.unpack(payload)
        if wire_sev not in _SEVERITY_MAP:
            raise PacketError(f"unknown EVENT severity code: {wire_sev}")
        severity = Severity.CRITICAL if code == codes.EV_FDIR_LIMIT_CRITICAL else _SEVERITY_MAP[wire_sev]
        zvezda_name = (
            codes.EVENT_ZVEZDA_NAMES.get(code)
            or codes.EVENT_NAMES.get(code)
            or f"FPGA_EVENT_0x{code:04X}"
        )
        channel = _event_channel(code, channel_id)
        msg = f"{zvezda_name} ch={channel} value={value} limit={limit}" if channel else (
            f"{zvezda_name} value={value} limit={limit}"
        )
        ev = Event(
            code=zvezda_name,
            severity=severity,
            subsystem=_event_subsystem(code),
            channel=channel,
            message=msg,
            level=_event_level(code, wire_sev),
            data={
                "wire_code": code,
                "wire_name": codes.EVENT_NAMES.get(code, ""),
                "wire_severity": wire_sev,
                "channel_id": channel_id,
                "value": value,
                "limit": limit,
            },
        )
        return _make_envelope(pkt, "fpga.supervisor", ev)

    if apid == codes.APID_TM_MODE:
        _require_len("MODE", payload, _TM_MODE.size)
        from_code, to_code, reason_code = _TM_MODE.unpack(payload)
        if from_code not in codes.MODE_NAMES:
            raise PacketError(f"unknown from_mode code: {from_code}")
        if to_code not in codes.MODE_NAMES:
            raise PacketError(f"unknown to_mode code: {to_code}")
        reason = codes.REASON_NAMES.get(reason_code, f"REASON_{reason_code}")
        mc = ModeChange(
            from_mode=Mode(codes.MODE_NAMES[from_code]),
            to_mode=Mode(codes.MODE_NAMES[to_code]),
            reason=reason,
        )
        return _make_envelope(pkt, "fpga.supervisor", mc)

    if apid == codes.APID_TM_HK:
        _require_len("HK", payload, _TM_HK.size)
        (
            mode,
            load_mask,
            shed_mask,
            flags,
            heater_duty_q10,
            tmr_mismatch_count,
            dup_mismatch_count,
            rx_crc_errors,
            uptime_s,
        ) = _TM_HK.unpack(payload)
        if mode not in codes.MODE_NAMES:
            raise PacketError(f"unknown HK mode code: {mode}")
        params = {
            "mode": float(mode + codes.MODE_PROTO_OFFSET),
            "load_mask": float(load_mask),
            "shed_mask": float(shed_mask),
            "flags": float(flags),
            "heater_duty_q10": float(heater_duty_q10),
            "tmr_mismatch_count": float(tmr_mismatch_count),
            "dup_mismatch_count": float(dup_mismatch_count),
            "rx_crc_errors": float(rx_crc_errors),
            "uptime_s": float(uptime_s),
        }
        return _make_envelope(pkt, "fpga.supervisor", Housekeeping(params=params))

    if apid == codes.APID_TM_TC_ACK:
        _require_len("TC_ACK", payload, _TM_TC_ACK.size)
        tc_apid, tc_seq, status, reason = _TM_TC_ACK.unpack(payload)
        if status not in codes.TC_ACK_STATUS_NAMES:
            raise PacketError(f"unknown TC_ACK status code: {status}")
        stage = codes.TC_ACK_STATUS_NAMES[status]
        tc_name = codes.TC_APID_NAMES.get(tc_apid, f"0x{tc_apid:03X}")
        reason_name = codes.TC_REASON_NAMES.get(reason, f"REASON_{reason}")
        detail = f"{tc_name} (0x{tc_apid:03X}): {reason_name} ({reason})"
        return _make_envelope(pkt, "fpga.tc", TcReport(tc_id=tc_seq, stage=stage, detail=detail))

    if apid == codes.APID_TM_ECHO:
        _require_len("ECHO", payload, _TM_ECHO.size)
        channel, flags, echo_us = _TM_ECHO.unpack(payload)
        range_m = echo_us * SPEED_OF_SOUND_M_S / 2_000_000.0 if (flags & codes.ECHO_FLAG_VALID) else 0.0
        params = {
            "channel": float(channel),
            "flags": float(flags),
            "echo_us": float(echo_us),
            "range_m": range_m,
        }
        return _make_envelope(pkt, f"fpga.sonar.{channel}", Housekeeping(params=params))

    if apid == codes.APID_TM_CUSUM:
        _require_len("CUSUM", payload, _TM_CUSUM.size)
        channel, flags, residual_q7, g_pos, g_neg = _TM_CUSUM.unpack(payload)
        params = {
            "channel": float(channel),
            "flags": float(flags),
            "residual_q7": float(residual_q7),
            "residual": residual_q7 / TEMP_SCALE_Q7,
            "g_pos": float(g_pos),
            "g_neg": float(g_neg),
        }
        return _make_envelope(pkt, f"fpga.cusum.{channel}", Housekeeping(params=params))

    if apid == codes.APID_TM_PROBE:
        return decode_probe_packet(pkt)

    raise PacketError(f"unsupported FPGA TM APID: 0x{apid:03X}")


def decode_fpga_packet(data: bytes) -> Envelope | ProbeChunk:
    """Decode one complete FPGA CCSDS TM packet from raw bytes."""
    return packet_to_fpga_item(decode(data))


class FpgaStreamDecoder:
    """Streaming UART byte decoder backed by :class:`~zvezda.ccsds.packet.PacketFramer`.

    Resynchronises across garbage bytes and bad CRCs while decoding valid FPGA TM packets.
    Optionally tracks active plausibility flags from ``0x210 THERMAL`` packets in
    :attr:`thermal_warnings` and :attr:`last_thermal_flags`.
    """

    def __init__(self, *, max_data_len: int = 1024, filter_apids: bool = True) -> None:
        apids = _TM_APIDS if filter_apids else None
        self.framer = PacketFramer(max_data_len=max_data_len, apids=apids)
        self.packets: int = 0
        self.decode_errors: int = 0
        self.last_thermal_flags: dict[str, int] = {}
        self.thermal_warnings: deque[dict[str, Any]] = deque(maxlen=256)
        self.last_power_flags: dict[str, int] = {}
        self.power_warnings: deque[dict[str, Any]] = deque(maxlen=256)

    @property
    def dropped_bytes(self) -> int:
        return self.framer.dropped_bytes

    @property
    def crc_errors(self) -> int:
        return self.framer.crc_errors

    def _decode_packets(self, pkts: list[Packet]) -> list[Envelope | ProbeChunk]:
        items: list[Envelope | ProbeChunk] = []
        for pkt in pkts:
            if pkt.packet_type != TM:
                self.decode_errors += 1
                continue
            try:
                item = packet_to_fpga_item(pkt)
            except PacketError:
                self.decode_errors += 1
                continue
            if pkt.apid == codes.APID_TM_THERMAL:
                node_id, flags, _temp_q7, _temp_c = decode_thermal_payload(pkt.payload)
                node = resolve_node_name(node_id)
                self.last_thermal_flags[node] = flags
                warns = thermal_plausibility_warnings(flags)
                if warns:
                    self.thermal_warnings.append({
                        "t_us": pkt.t_us,
                        "seq": pkt.seq,
                        "node": node,
                        "flags": flags,
                        "warnings": warns,
                    })
            elif pkt.apid == codes.APID_TM_POWER:
                group_id, flags, _power_mw = _TM_POWER.unpack(pkt.payload)
                group = resolve_group_name(group_id)
                self.last_power_flags[group] = flags
                warns = power_flag_warnings(flags)
                if warns:
                    self.power_warnings.append({
                        "t_us": pkt.t_us,
                        "seq": pkt.seq,
                        "group": group,
                        "flags": flags,
                        "warnings": warns,
                    })
            self.packets += 1
            items.append(item)
        return items

    def feed(self, chunk: bytes) -> list[Envelope | ProbeChunk]:
        """Feed raw stream bytes and return decoded envelopes / probe chunks."""
        return self._decode_packets(self.framer.feed(chunk))

    def flush(self) -> list[Envelope | ProbeChunk]:
        """Flush buffered bytes at end of stream to recover any trailing packets."""
        return self._decode_packets(self.framer.flush())

    def reset(self) -> None:
        """Reset framing buffer, counters, and thermal flag metadata."""
        self.framer.reset()
        self.packets = 0
        self.decode_errors = 0
        self.last_thermal_flags.clear()
        self.thermal_warnings.clear()
        self.last_power_flags.clear()
        self.power_warnings.clear()
