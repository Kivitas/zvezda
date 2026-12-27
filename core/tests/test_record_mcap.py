"""MCAP recorder and replayer."""
import json
import math
import re
from dataclasses import replace
from pathlib import Path

import pytest
from mcap.reader import make_reader

from tests.fixtures.sample_envelopes import sample_envelopes
from zvezda.messages import Envelope, Event, Residual, Severity, SourceKind, ThermalReading
from zvezda.record import Recorder, Replayer, config_hash, schema_hash

FIXTURE = Path(__file__).parent / "fixtures" / "sample_v1.mcap"
SAMPLES = sample_envelopes()


def _record(path, envelopes, meta=None):
    with Recorder(path, meta or {}) as rec:
        for env in envelopes:
            rec.write(env)
    return path


def _replayed(envelopes):
    return [replace(e, replayed=True) for e in envelopes]


def test_round_trip(tmp_path):
    path = _record(tmp_path / "a.mcap", SAMPLES)
    with Replayer(path) as rep:
        assert list(rep) == _replayed(SAMPLES)
        assert list(rep) == _replayed(SAMPLES)  # re-iterable
        assert {e.kind for e in rep} == {e.kind for e in SAMPLES}


def test_log_time_order_and_stable_ties(tmp_path):
    def env(seq, t_us, payload):
        return Envelope("s", SourceKind.SIM, seq, t_us, payload)

    hot, res = ThermalReading("mcu", 1.0), Residual("thermal.mcu", 0.0, 1.0, 0.0)
    written = [env(0, 300, hot), env(1, 100, res), env(2, 100, hot), env(3, 100, res), env(4, 200, hot)]
    with Replayer(_record(tmp_path / "o.mcap", written)) as rep:
        assert [e.seq for e in rep] == [1, 2, 3, 4, 0]


def test_ties_survive_many_chunks(tmp_path):
    written = [Envelope("s" * 200, SourceKind.SIM, i, i // 50, SAMPLES[i % 10].payload)
               for i in range(8000)]
    with Replayer(_record(tmp_path / "big.mcap", written)) as rep:
        assert [e.seq for e in rep] == list(range(8000))


def test_type_filter(tmp_path):
    path = _record(tmp_path / "f.mcap", SAMPLES)
    with Replayer(path, types=["event", "thermal"]) as rep:
        assert [e.type for e in rep] == ["thermal", "event"]
    with Replayer(path, types="mode") as rep:
        assert [e.type for e in rep] == ["mode"]
    with pytest.raises(ValueError):
        Replayer(path, types=["nope"])


def test_header(tmp_path):
    cfg = tmp_path / "c.yaml"
    cfg.write_text("a: 1\n")
    meta = {"seed": 7, "scenario": "s1", "config_paths": [cfg], "note": "hi"}
    with Replayer(_record(tmp_path / "h.mcap", [], meta)) as rep:
        header = rep.header()
        assert list(rep) == []
    assert header["seed"] == 7 and header["scenario"] == "s1" and header["note"] == "hi"
    assert header["schema_hash"] == schema_hash() and re.fullmatch(r"[0-9a-f]{64}", schema_hash())
    assert header["config_hash"] == config_hash([cfg])
    assert header["created_by"] == "zvezda"
    assert header["git_sha"] == "unknown" or re.fullmatch(r"[0-9a-f]{40,64}", header["git_sha"])


def test_foxglove_conventions(tmp_path):
    path = _record(tmp_path / "x.mcap", SAMPLES)
    with open(path, "rb") as f:
        for schema, channel, message in make_reader(f).iter_messages():
            doc = json.loads(message.data)
            assert channel.topic == f"/zvezda/{doc['type']}"
            assert channel.message_encoding == "json" and schema.encoding == "jsonschema"
            assert json.loads(schema.data)["type"] == "object"
            assert message.log_time == message.publish_time == doc["t_aligned_us"] * 1000


def test_nonfinite_values_are_strict_json_and_round_trip(tmp_path):
    data = {"stat": math.inf, "list": [-math.inf, None]}
    envs = [
        Envelope("s", SourceKind.SIM, 0, 1, Event("X", Severity.INFO, "a", "", "m", data=data)),
        Envelope("s", SourceKind.SIM, 1, 2, ThermalReading("mcu", math.nan)),
    ]
    path = _record(tmp_path / "n.mcap", envs)
    with open(path, "rb") as f:
        for _, _, message in make_reader(f).iter_messages():
            json.loads(message.data, parse_constant=lambda s: pytest.fail(s))
    with Replayer(path) as rep:
        event, reading = list(rep)
    assert event.payload.data == data
    assert math.isnan(reading.payload.temp_c)


def test_write_after_close(tmp_path):
    rec = Recorder(tmp_path / "c.mcap", {})
    rec.close()
    rec.close()
    with pytest.raises(ValueError):
        rec.write(SAMPLES[0])


def test_old_recording_still_decodes():
    """Regression: the stored v1 file must decode in every later version. Never regenerate it."""
    with Replayer(FIXTURE) as rep:
        header = rep.header()
        assert list(rep) == _replayed(SAMPLES)
    assert header["scenario"] == "fixture_v1" and header["seed"] == 42
