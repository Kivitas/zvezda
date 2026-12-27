"""Packet decode path of the ingest, without a broker."""
import math

from zvezda.ccsds import TC, SequenceCounter, decode, envelope_to_packet, packet_to_envelope
from zvezda.hw import GroundClock, MqttIngest, SerialIngest, wire
from zvezda.hw.ingest import UNSYNCED_UNCERTAINTY_US
from zvezda.messages import Envelope, Event, Severity, SourceKind, TcReport, ThermalReading


def node_env(payload, seq=0, t_dev=5_000_000, source="hw.probe.fpga"):
    return Envelope(source, SourceKind.HW, seq, t_dev, payload, t_sample_device_us=t_dev)


def reading(seq=0, t_dev=5_000_000, temp=25.0):
    return node_env(ThermalReading("fpga", temp), seq, t_dev)


def sync(ing, counter, t_dev):
    """Answer the ingest's own request the way a node does."""
    ing.send_sync_request("node1")
    t1 = ing.nodes["node1"].pending_sync[-1]
    env = wire.hk("hw.node1", 0, t_dev, {"t_ground_us": t1, "t_dev_rx_us": t_dev, "t_dev_tx_us": t_dev + 100})
    ing.handle_message("node1", "sync", envelope_to_packet(env, counter=counter))


def test_decode_align_and_counters():
    ing, c = MqttIngest(clock=GroundClock()), SequenceCounter()
    ing.handle_message("node1", "tm", envelope_to_packet(reading(), counter=c))
    (first,) = ing.poll()
    assert first.kind is SourceKind.HW and first.t_sample_device_us == 5_000_000
    assert first.t_aligned_us == first.t_host_rx_us and first.sync_uncertainty_us == UNSYNCED_UNCERTAINTY_US

    sync(ing, c, 6_000_000)
    assert ing.poll() == []                       # sync replies are consumed
    ing.handle_message("node1", "tm", envelope_to_packet(reading(1, 6_100_000), counter=c))
    (second,) = ing.poll()
    assert second.sync_uncertainty_us < UNSYNCED_UNCERTAINTY_US
    assert abs(second.t_aligned_us - second.t_host_rx_us - 100_000) < 50_000

    envelope_to_packet(reading(2), counter=c)     # lost on the way
    good = envelope_to_packet(reading(3, 6_200_000), counter=c)
    bad = bytearray(good)
    bad[-3] ^= 0xFF
    ing.handle_message("node1", "tm", bytes(bad))
    ing.handle_message("node1", "tm", b"garbage")
    ing.handle_message("node1", "tm", good)
    s = ing.stats("node1")
    assert (s.seq_gaps, s.crc_errors, s.decode_errors, s.sync_replies) == (1, 1, 1, 1)
    assert math.isfinite(ing.link("node1")["sync_uncertainty_us"]) and ing.link("node1")["connected"]


def test_node_cannot_send_ground_products_and_duplicates_are_dropped():
    ing = MqttIngest()
    spoof = node_env(ThermalReading("fpga", 1.0), source="ground.twin")
    fault = node_env(Event("FAULT_INJECTED", Severity.INFO, "fdir", "", "x"), source="onboard.supervisor")
    for env in (spoof, fault):
        ing.handle_message("node1", "tm", envelope_to_packet(env))
    assert ing.poll() == [] and ing.stats("node1").rejected == 2
    ack = envelope_to_packet(node_env(TcReport(3, "COMPLETED"), source="onboard.tc"))
    ing.handle_message("node1", "tc_ack", ack)
    ing.handle_message("node1", "tc_ack", ack)    # QoS 1 redelivery
    assert len(ing.poll()) == 1
    ing.handle_message("other", "tm", ack)        # unknown node: ignored
    assert ing.poll() == []


def test_unsolicited_sync_reply_is_ignored():
    ing = MqttIngest()
    env = wire.hk("hw.node1", 0, 1, {"t_ground_us": 5, "t_dev_rx_us": 1, "t_dev_tx_us": 2})
    ing.handle_message("node1", "sync", envelope_to_packet(env))
    assert ing.stats("node1").rejected == 1 and not ing.nodes["node1"].sync.synced


class _Stream:
    def __init__(self):
        self.written = bytearray()

    def write(self, data):
        self.written += data

    def read(self, n):
        return b""


def test_serial_ingest_frames_a_byte_stream_and_sends_tc():
    stream, c = _Stream(), SequenceCounter()
    ing = SerialIngest("fpga1", stream=stream)
    blob = b"\x00noise" + envelope_to_packet(reading(), counter=c) + envelope_to_packet(reading(1), counter=c)
    for i in range(0, len(blob), 7):
        ing.feed(blob[i:i + 7])
    assert [e.seq for e in ing.poll()] == [0, 1]
    ing._open = True
    assert ing.send_heartbeat("fpga1")
    pkt = decode(bytes(stream.written))
    assert pkt.packet_type == TC and packet_to_envelope(pkt).payload.params == {wire.HEARTBEAT_KEY: 1.0}
