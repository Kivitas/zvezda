"""Space Packet encode/decode and stream framing."""
import pytest

from zvezda.ccsds import packet
from zvezda.ccsds.packet import TC, TM, CrcError, LengthError, PacketError, PacketFramer, VersionError


def test_crc_known_vector():
    assert packet.crc16(b"123456789") == 0x29B1


def test_round_trip():
    data = packet.encode(0x123, 4095, 1_234_567_890, b"hello", packet_type=TC)
    pkt = packet.decode(data)
    assert (pkt.apid, pkt.seq, pkt.t_us, pkt.payload, pkt.packet_type) == (
        0x123, 4095, 1_234_567_890, b"hello", TC)


def test_header_bit_packing():
    data = packet.encode(0x7AB, 0x2ABC, 0x0102030405060708, b"xyz", packet_type=TM)
    assert data[:2] == bytes([0x0F, 0xAB])  # version 0, TM, sec-hdr, APID 0x7AB
    assert data[2:4] == bytes([0xEA, 0xBC])  # unsegmented, count 0x2ABC
    assert int.from_bytes(data[4:6], "big") == len(data) - 6 - 1 == 8 + 3 + 2 - 1
    assert data[6:14] == bytes(range(1, 9))
    assert packet.encode(1, 0, 0, b"", packet_type=TC)[0] == 0x18


@pytest.mark.parametrize("args", [(0x800, 0, 0, b""), (1, 0x4000, 0, b""), (1, 0, -1, b""),
                                  (1, 0, 0, b"", 2), (1, 0, 0, bytes(packet.MAX_PAYLOAD_LEN + 1))])
def test_encode_rejects_out_of_range(args):
    with pytest.raises(PacketError):
        packet.encode(*args)


def test_largest_payload():
    payload = bytes(packet.MAX_PAYLOAD_LEN)
    assert packet.decode(packet.encode(1, 0, 0, payload)).payload == payload


def test_decode_errors():
    good = packet.encode(0x10, 1, 2, b"abc")
    with pytest.raises(CrcError):
        packet.decode(good[:-1] + bytes([good[-1] ^ 1]))
    with pytest.raises(LengthError):
        packet.decode(good[:-1])
    with pytest.raises(LengthError):
        packet.decode(good + b"\0")
    with pytest.raises(LengthError):
        packet.decode(good[:4])
    with pytest.raises(LengthError):
        packet.decode(bytes([0x08, 0x10, 0xC0, 0, 0, 1, 0, 0]))
    with pytest.raises(VersionError):
        packet.decode(bytes([good[0] | 0x20]) + good[1:])


def _packets():
    return [packet.encode(0x10 + i, i, i * 100, bytes([i]) * (i + 1)) for i in range(5)]


@pytest.mark.parametrize("chunk", [1, 3, 7, 1000])
def test_framer_split_chunks_with_garbage(chunk):
    a, b, c, d, e = _packets()
    stream = b"\xff\x00garbage" + a + b + b"\x08" * 11 + c + d + b"\x13\x37" + e
    framer = PacketFramer()
    found = []
    for i in range(0, len(stream), chunk):
        found += framer.feed(stream[i:i + chunk])
    found += framer.flush()
    assert [p.seq for p in found] == [0, 1, 2, 3, 4]


def test_framer_resyncs_after_corruption_and_truncation():
    a, b, c, d, _ = _packets()
    bad = bytearray(b)
    bad[-3] ^= 0xFF
    framer = PacketFramer()
    found = framer.feed(a + bytes(bad) + c[:9] + d) + framer.flush()
    assert [p.seq for p in found] == [0, 3]
    assert framer.crc_errors >= 1
    assert framer.dropped_bytes == len(b) + 9


def test_framer_flush_recovers_packet_behind_false_header():
    a = _packets()[0]
    false_header = bytes([0x08, 0x10, 0xC0, 0x00, 0x10, 0x00])  # claims 4097 bytes
    framer = PacketFramer()
    assert framer.feed(false_header + a) == []
    assert [p.seq for p in framer.flush()] == [0]


def test_framer_apid_filter_and_reset():
    a, b = _packets()[:2]
    framer = PacketFramer(apids=[0x11])
    assert [p.apid for p in framer.feed(a + b)] == [0x11]
    framer.reset()
    assert framer.dropped_bytes == 0


def test_framer_default_accepts_large_packets():
    payload = bytes(range(256)) * 56  # 14 KB
    big = packet.encode(0x102, 1, 2, payload)
    largest = packet.encode(0x102, 2, 3, bytes(packet.MAX_PAYLOAD_LEN))
    framer = PacketFramer()
    stream = big + largest
    found = []
    for i in range(0, len(stream), 1024):
        found += framer.feed(stream[i:i + 1024])
    assert [p.payload for p in found] == [payload, bytes(packet.MAX_PAYLOAD_LEN)]
    assert (framer.dropped_bytes, framer.length_rejects) == (0, 0)


def test_framer_counts_length_rejects_apart_from_noise():
    good = packet.encode(0x10, 1, 2, b"ok")
    framer = PacketFramer(max_data_len=64)
    assert framer.feed(b"\xff" * 10) == []
    assert framer.length_rejects == 0
    oversize = packet.encode(0x10, 0, 0, bytes(100))
    assert [p.seq for p in framer.feed(oversize + good)] == [1]
    assert framer.length_rejects == 1
    assert framer.dropped_bytes == 10 + len(oversize)
    framer.reset()
    assert framer.length_rejects == 0
