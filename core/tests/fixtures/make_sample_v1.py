"""Generate sample_v1.mcap. It was run once; do NOT regenerate to make a failing test pass.

The stored file stands for "an old recording" that every later version must still decode.
Usage (from core/): python -m tests.fixtures.make_sample_v1
"""
from pathlib import Path

from zvezda.record import Recorder

from .sample_envelopes import sample_envelopes

PATH = Path(__file__).with_name("sample_v1.mcap")

if __name__ == "__main__":
    if PATH.exists():
        raise SystemExit(f"{PATH} exists; refusing to overwrite")
    meta = {"seed": 42, "scenario": "fixture_v1", "config_hash": "fixture", "created_by": "make_sample_v1"}
    with Recorder(PATH, meta) as rec:
        for env in sample_envelopes():
            rec.write(env)
