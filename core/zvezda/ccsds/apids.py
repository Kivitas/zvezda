"""APID assignment and envelope <-> packet helpers.

The packet payload is the whole protobuf ``zvezda.v1.Envelope``, so nothing is lost on the way.
"""
from __future__ import annotations

from google.protobuf.message import DecodeError

from zvezda.messages import Envelope

from . import packet
from .convert import from_proto, to_proto
from .pb import zvezda_pb2 as pb

APID_BY_TYPE: dict[str, int] = {
    "thermal": 0x010,
    "power": 0x011,
    "event": 0x020,
    "mode": 0x021,
    "housekeeping": 0x030,
    "tc_report": 0x040,
    "load_cmd": 0x050,
    "prediction": 0x100,
    "residual": 0x101,
    "incident": 0x102,
}
TYPE_BY_APID: dict[int, str] = {apid: name for name, apid in APID_BY_TYPE.items()}


def envelope_to_packet(env: Envelope, packet_type: int = packet.TM) -> bytes:
    """Encode an envelope as a Space Packet.

    The sequence count is ``env.seq`` modulo 16384. The time header holds the device sample time,
    or the aligned time when there is no device time.
    """
    return packet.encode(
        APID_BY_TYPE[env.type],
        env.seq & 0x3FFF,
        env.t_sample_device_us or env.t_aligned_us,
        to_proto(env).SerializeToString(deterministic=True),
        packet_type,
    )


def packet_to_envelope(data: bytes | packet.Packet) -> Envelope:
    """Decode packet bytes (or an already decoded :class:`~.packet.Packet`) into an envelope."""
    pkt = data if isinstance(data, packet.Packet) else packet.decode(data)
    try:
        env = from_proto(pb.Envelope.FromString(pkt.payload))
    except DecodeError as exc:
        raise packet.PacketError(f"payload is not a protobuf envelope: {exc}") from exc
    if APID_BY_TYPE[env.type] != pkt.apid:
        raise packet.PacketError(f"APID {pkt.apid:#05x} does not match payload type {env.type!r}")
    return env
