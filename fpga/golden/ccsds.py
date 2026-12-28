"""Models of ``rtl/ccsds_framer.v`` and ``rtl/ccsds_deframer.v`` on top of the ground codec."""
from zvezda.ccsds import packet

SEQ_SLOTS = 128          # framer sequence table is indexed by APID[6:0]
TC_APIDS = range(0x280, 0x300)


class Framer:
    """Sequence-counting wrapper around :func:`packet.encode`."""

    def __init__(self, max_payload: int = 256) -> None:
        self.max_payload = max_payload
        self.seq = [0] * SEQ_SLOTS

    def frame(self, apid: int, t_us: int, payload: bytes, packet_type: int = packet.TM) -> bytes:
        """Bytes emitted for one input packet (empty if the payload overflows the buffer)."""
        if len(payload) > self.max_payload:
            return b""
        slot = apid % SEQ_SLOTS
        out = packet.encode(apid, self.seq[slot], t_us, payload, packet_type)
        self.seq[slot] = (self.seq[slot] + 1) % 0x4000
        return out


class Deframer(packet.PacketFramer):
    """``PacketFramer`` that only accepts telecommands the RTL can hold."""

    def __init__(self, max_payload: int = 32) -> None:
        super().__init__(max_data_len=max_payload + packet.TIME_LEN + packet.CRC_LEN, apids=TC_APIDS)

    def _plausible(self) -> bool:
        return bool(self._buf[0] & 0x10) and super()._plausible()
