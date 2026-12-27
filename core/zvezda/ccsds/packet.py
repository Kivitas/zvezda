"""CCSDS Space Packet (CCSDS 133.0-B) encode, decode and stream framing.

Layout (big-endian)::

    primary header    6 bytes  version(3)=0 type(1) sec-hdr-flag(1) APID(11)
                               seq-flags(2) seq-count(14)
                               data-length(16) = len(data field) - 1
    secondary header  8 bytes  on-board time in microseconds (uint64)
    payload           n bytes
    CRC               2 bytes  CRC-16/CCITT-FALSE over every preceding byte
"""
from __future__ import annotations

import binascii
import struct
from collections.abc import Collection
from dataclasses import dataclass

TM = 0
TC = 1
SEQ_UNSEGMENTED = 0b11
APID_IDLE = 0x7FF
PRIMARY_HEADER_LEN = 6
TIME_LEN = 8
CRC_LEN = 2
# Largest data field the 16-bit length word can describe; shared by encode() and PacketFramer.
MAX_DATA_FIELD_LEN = 65536
MAX_PAYLOAD_LEN = MAX_DATA_FIELD_LEN - TIME_LEN - CRC_LEN

_HEADER = struct.Struct(">HHH")
_TIME = struct.Struct(">Q")


class PacketError(ValueError):
    """A packet is malformed."""


class VersionError(PacketError):
    """Unsupported packet version number."""


class LengthError(PacketError):
    """Byte count disagrees with the header, or a size limit is exceeded."""


class CrcError(PacketError):
    """CRC check failed."""


@dataclass(frozen=True)
class Packet:
    """A decoded Space Packet."""

    apid: int
    seq: int
    t_us: int
    payload: bytes
    packet_type: int = TM
    seq_flags: int = SEQ_UNSEGMENTED


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: polynomial 0x1021, init 0xFFFF, no reflection, no final XOR."""
    return binascii.crc_hqx(data, 0xFFFF)


def encode(apid: int, seq: int, t_us: int, payload: bytes, packet_type: int = TM) -> bytes:
    """Build one unsegmented packet with time secondary header and CRC."""
    if not 0 <= apid <= 0x7FF:
        raise PacketError(f"APID out of range: {apid}")
    if not 0 <= seq <= 0x3FFF:
        raise PacketError(f"sequence count out of range: {seq}")
    if packet_type not in (TM, TC):
        raise PacketError(f"packet type must be TM or TC: {packet_type}")
    if not 0 <= t_us < 2**64:
        raise PacketError(f"time out of range: {t_us}")
    if len(payload) > MAX_PAYLOAD_LEN:
        raise LengthError(f"payload too long: {len(payload)} bytes")
    word0 = (packet_type << 12) | (1 << 11) | apid
    word1 = (SEQ_UNSEGMENTED << 14) | seq
    header = _HEADER.pack(word0, word1, TIME_LEN + len(payload) + CRC_LEN - 1)
    body = header + _TIME.pack(t_us) + payload
    return body + crc16(body).to_bytes(CRC_LEN, "big")


def decode(data: bytes) -> Packet:
    """Decode exactly one packet.

    Raises :class:`VersionError`, :class:`LengthError`, :class:`CrcError` or :class:`PacketError`.
    """
    if len(data) < PRIMARY_HEADER_LEN:
        raise LengthError("shorter than the primary header")
    word0, word1, length = _HEADER.unpack_from(data)
    if word0 >> 13:
        raise VersionError(f"unsupported version {word0 >> 13}")
    if len(data) != PRIMARY_HEADER_LEN + length + 1:
        raise LengthError(f"header says {PRIMARY_HEADER_LEN + length + 1} bytes, got {len(data)}")
    if length + 1 < TIME_LEN + CRC_LEN:
        raise LengthError("data field too short for time and CRC")
    if crc16(data[:-CRC_LEN]) != int.from_bytes(data[-CRC_LEN:], "big"):
        raise CrcError("CRC mismatch")
    if not word0 & 0x0800:
        raise PacketError("secondary header flag not set")
    return Packet(
        apid=word0 & 0x7FF,
        seq=word1 & 0x3FFF,
        t_us=_TIME.unpack_from(data, PRIMARY_HEADER_LEN)[0],
        payload=bytes(data[PRIMARY_HEADER_LEN + TIME_LEN:-CRC_LEN]),
        packet_type=(word0 >> 12) & 1,
        seq_flags=word1 >> 14,
    )


class PacketFramer:
    """Find packets in an unframed byte stream (e.g. UART) and resync after corruption.

    A candidate is accepted only if its header is plausible and its CRC is valid; otherwise one
    byte is discarded and the search continues. A false header can delay following packets by at
    most ``max_data_len`` bytes of further input (:meth:`flush` recovers them at end of stream). The
    default accepts everything :func:`encode` can produce; on a slow or noisy link, lower it to the
    largest data field actually sent.

    Counters: ``dropped_bytes`` is every byte discarded while searching, ``crc_errors`` the complete
    candidates that failed the CRC, and ``length_rejects`` the otherwise plausible headers whose
    length exceeded ``max_data_len`` (their bytes are also discarded, so they count as dropped).
    """

    def __init__(self, max_data_len: int = MAX_DATA_FIELD_LEN, apids: Collection[int] | None = None) -> None:
        self.max_data_len = max_data_len
        self.apids = None if apids is None else frozenset(apids)
        self.dropped_bytes = 0
        self.crc_errors = 0
        self.length_rejects = 0
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> list[Packet]:
        """Add received bytes and return every packet now complete."""
        self._buf += chunk
        return self._scan()

    def flush(self) -> list[Packet]:
        """End of stream: recover packets hidden behind an incomplete false header, then clear."""
        packets: list[Packet] = []
        while self._buf:
            self._drop()
            packets += self._scan()
        return packets

    def reset(self) -> None:
        """Discard buffered bytes and zero the counters."""
        self._buf.clear()
        self.dropped_bytes = 0
        self.crc_errors = 0
        self.length_rejects = 0

    def _drop(self) -> None:
        del self._buf[0]
        self.dropped_bytes += 1

    def _plausible(self) -> bool:
        word0, word1, length = _HEADER.unpack_from(self._buf)
        if not (
            word0 >> 13 == 0
            and word0 & 0x0800
            and word1 >> 14 == SEQ_UNSEGMENTED
            and length + 1 >= TIME_LEN + CRC_LEN
            and (self.apids is None or word0 & 0x7FF in self.apids)
        ):
            return False
        if length + 1 > self.max_data_len:
            self.length_rejects += 1
            return False
        return True

    def _scan(self) -> list[Packet]:
        packets: list[Packet] = []
        while len(self._buf) >= PRIMARY_HEADER_LEN:
            if not self._plausible():
                self._drop()
                continue
            total = PRIMARY_HEADER_LEN + _HEADER.unpack_from(self._buf)[2] + 1
            if len(self._buf) < total:
                break
            try:
                packet = decode(bytes(self._buf[:total]))
            except CrcError:
                self.crc_errors += 1
                self._drop()
                continue
            packets.append(packet)
            del self._buf[:total]
        return packets
