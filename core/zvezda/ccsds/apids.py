"""APID assignment and envelope <-> packet helpers.

The packet payload is the whole protobuf ``zvezda.v1.Envelope``, so nothing is lost on the way.

APIDs are assigned per payload type and shared by all nodes. CCSDS 133.0-B counts packets per APID,
so pass a :class:`SequenceCounter` to :func:`envelope_to_packet` to get a conforming sequence count;
the envelope's own per-source ``seq`` still travels inside the payload.

Per-node APIDs (for broker ACLs, plan section 5.5) are future work. :func:`apid_for` is the hook for
them; :func:`envelope_to_packet` and :func:`packet_to_envelope` currently use the shared APIDs only.
"""
from __future__ import annotations

import threading
from collections.abc import Mapping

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


# Node offsets must be multiples of this, so that no two (node, type) pairs share an APID.
NODE_APID_STEP = 0x100
FPGA_APID_MIN = 0x200
FPGA_APID_MAX = 0x2FF


def apid_for(env: Envelope, node_offset_map: Mapping[str, int] | None = None) -> int:
    """APID for an envelope: the type's APID plus the offset of ``env.source_id``, if mapped."""
    offset = (node_offset_map or {}).get(env.source_id, 0)
    apid = APID_BY_TYPE[env.type] + offset
    if (
        offset % NODE_APID_STEP
        or not 0 <= offset
        or offset == 0x200
        or FPGA_APID_MIN <= apid <= FPGA_APID_MAX
        or apid >= packet.APID_IDLE
    ):
        raise packet.PacketError(f"invalid node APID offset for {env.source_id!r}: {offset:#x}")
    return apid


class SequenceCounter:
    """Per-APID 14-bit packet sequence count, starting at 0 and wrapping after 16383."""

    def __init__(self) -> None:
        self._next: dict[int, int] = {}
        self._lock = threading.Lock()

    def next(self, apid: int) -> int:
        """Return the count for the next packet on ``apid`` and advance it."""
        with self._lock:
            count = self._next.get(apid, 0)
            self._next[apid] = (count + 1) & 0x3FFF
        return count


def envelope_to_packet(
    env: Envelope, packet_type: int = packet.TM, counter: SequenceCounter | None = None
) -> bytes:
    """Encode an envelope as a Space Packet.

    The sequence count comes from ``counter`` (per APID) if given, else it is ``env.seq`` modulo
    16384. The time header holds the device sample time, or the aligned time when there is no
    device time.
    """
    apid = apid_for(env)
    payload = to_proto(env).SerializeToString(deterministic=True)
    seq = env.seq & 0x3FFF
    # An oversize payload is rejected by encode(); do not consume a count for it.
    if counter is not None and len(payload) <= packet.MAX_PAYLOAD_LEN:
        seq = counter.next(apid)
    return packet.encode(
        apid, seq, env.t_sample_device_us or env.t_aligned_us, payload, packet_type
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
