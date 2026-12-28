"""Protobuf round trip and envelope <-> packet helpers."""
import math
from dataclasses import fields, replace

import numpy as np
import pytest

from tests.fixtures.sample_envelopes import sample_envelopes
from zvezda.ccsds import (
    APID_BY_TYPE,
    SequenceCounter,
    apid_for,
    envelope_to_packet,
    from_proto,
    packet,
    packet_to_envelope,
    to_proto,
)
from zvezda.ccsds.pb import zvezda_pb2 as pb
from zvezda.messages import PAYLOAD_TYPES, Envelope, Event, Mode, Severity, SourceKind, ThermalReading

SAMPLES = sample_envelopes()


def _types(value):
    """Type tree, so that 3 vs 3.0 vs True differences are caught."""
    if isinstance(value, dict):
        return {k: _types(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_types(v) for v in value]
    return type(value)


def test_samples_cover_every_payload_type():
    assert {e.type for e in SAMPLES} == set(PAYLOAD_TYPES) == set(APID_BY_TYPE)


def test_proto_mirrors_dataclasses():
    oneof = {f.name: f.message_type for f in pb.Envelope.DESCRIPTOR.oneofs_by_name["payload"].fields}
    assert set(oneof) == set(PAYLOAD_TYPES)
    for name, cls in PAYLOAD_TYPES.items():
        assert {f.name for f in fields(cls)} == set(oneof[name].fields_by_name) - {"data_ints"}
    envelope_fields = {f.name for f in fields(Envelope)} - {"payload"}
    assert envelope_fields == set(pb.Envelope.DESCRIPTOR.fields_by_name) - set(oneof)
    for enum_cls, pb_enum, prefix in ((Severity, pb.Severity, "SEVERITY_"), (Mode, pb.Mode, "MODE_"),
                                      (SourceKind, pb.SourceKind, "SOURCE_KIND_")):
        assert set(pb_enum.keys()) - {prefix + "UNSPECIFIED"} == {prefix + m.value for m in enum_cls}


@pytest.mark.parametrize("env", SAMPLES, ids=lambda e: e.type)
def test_proto_round_trip(env):
    env = replace(env, replayed=True)
    back = from_proto(pb.Envelope.FromString(to_proto(env).SerializeToString()))
    assert back == env
    assert _types(back.to_dict()) == _types(env.to_dict())


@pytest.mark.parametrize("env", SAMPLES, ids=lambda e: e.type)
def test_packet_round_trip(env):
    data = envelope_to_packet(env)
    pkt = packet.decode(data)
    assert (pkt.apid, pkt.seq, pkt.t_us) == (APID_BY_TYPE[env.type], env.seq, env.t_sample_device_us)
    assert packet_to_envelope(data) == env
    assert packet_to_envelope(pkt) == env


def test_default_valued_payload_keeps_oneof():
    env = Envelope("s", SourceKind.SIM, 0, 0, ThermalReading("", 0.0))
    assert from_proto(to_proto(env)) == env


def test_numpy_and_nonfinite_values():
    data = {"stat": np.float32(1.5), "n": np.int64(3), "arr": np.arange(2), "inf": math.inf}
    env = Envelope("s", SourceKind.SIM, 1, 1, Event("X", Severity.LOW, "a", "", "m", data=data))
    out = from_proto(to_proto(env)).payload.data
    assert out == {"stat": 1.5, "n": 3, "arr": [0, 1], "inf": math.inf}
    assert type(out["n"]) is int


def test_sequence_count_wraps_but_seq_is_kept():
    env = replace(SAMPLES[0], seq=70_000)
    assert packet.decode(envelope_to_packet(env)).seq == 70_000 % 16384
    assert packet_to_envelope(envelope_to_packet(env)).seq == 70_000


def test_counter_counts_per_apid():
    thermal = next(e for e in SAMPLES if e.type == "thermal")
    power = next(e for e in SAMPLES if e.type == "power")
    counter = SequenceCounter()
    envs = [replace(thermal, seq=900), replace(power, seq=5), replace(thermal, source_id="other", seq=3)]
    data = [envelope_to_packet(e, counter=counter) for e in envs]
    assert [packet.decode(d).seq for d in data] == [0, 0, 1]
    assert [packet_to_envelope(d) for d in data] == envs


def test_counter_wraps_at_16384():
    counter = SequenceCounter()
    assert [counter.next(0x10) for _ in range(16384)] == list(range(16384))
    assert counter.next(0x10) == 0
    assert counter.next(0x11) == 0


def test_apid_for_node_offsets():
    env = replace(SAMPLES[0], source_id="n1")
    base = APID_BY_TYPE[env.type]
    assert apid_for(env) == apid_for(env, {"n2": 0x100}) == base
    assert apid_for(env, {"n1": 0x300}) == base + 0x300
    for bad in (1, -0x100, 0x200, 0x800):
        with pytest.raises(packet.PacketError):
            apid_for(env, {"n1": bad})


def test_bad_inputs():
    with pytest.raises(ValueError):
        from_proto(pb.Envelope())
    body = to_proto(SAMPLES[0]).SerializeToString()
    with pytest.raises(packet.PacketError):
        packet_to_envelope(packet.encode(APID_BY_TYPE["power"], 0, 0, body))
    with pytest.raises(packet.PacketError):
        packet_to_envelope(packet.encode(APID_BY_TYPE["thermal"], 0, 0, b"\xff\xff\xff"))


def test_stored_wire_bytes_still_decode():
    """Golden v1 packet: fails if field numbers or the packet layout change."""
    env = Envelope("g", SourceKind.HW, 5, 77, ThermalReading("mcu", 21.5))
    assert packet_to_envelope(bytes.fromhex(GOLDEN)) == env


GOLDEN = "0810c0050024000000000000004d080112016718022805404d520e0a036d63751100000000008035406d8f"
