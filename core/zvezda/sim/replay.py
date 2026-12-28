"""Replay a recording through fresh ground stages and check the outputs are identical (ZV-SYS-003).

Usage::

    python -m zvezda.sim.replay recordings/tmp/cfs1.mcap [--report-dir DIR]

The recording holds every envelope of the run. Envelopes from the ground stages
(``ground.twin``, ``ground.anomaly``, ``ground.incident``, ``ground.autopsy``) are the
*recorded outputs*; everything else (plant sensors, onboard supervisor / TC, heartbeat,
truth markers) is the *input*. The inputs are fed in recorded order to a new
:class:`~zvezda.pipeline.GroundSegment` built from the header (anomaly preset, config
hash, recording name), and the regenerated outputs and final autopsy reports are compared
with the recorded ones. Exit status 0 = identical.
"""
from __future__ import annotations

import argparse
import json
import logging
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from zvezda.messages import Envelope
from zvezda.pipeline import GroundSegment, is_ground_output
from zvezda.record import Replayer, schema_hash

log = logging.getLogger(__name__)


def _canon(env: Envelope) -> dict[str, Any]:
    d = env.to_dict()
    d["replayed"] = False
    return json.loads(json.dumps(d, sort_keys=True, default=str))


@dataclass
class ReplayResult:
    """Outcome of :func:`replay_check`."""
    identical: bool
    n_inputs: int
    n_recorded: int
    n_replayed: int
    first_mismatch: int | None = None
    detail: str = ""
    reports: dict[str, dict[str, Any]] = field(default_factory=dict)
    recorded_events: list[dict[str, Any]] = field(default_factory=list)
    replayed_events: list[dict[str, Any]] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)


def ground_from_header(header: dict[str, Any]) -> GroundSegment:
    """A fresh GroundSegment (or HilGround for ``hw``/``virtual``) configured from the header."""
    preset = header.get("anomaly_preset") or ""
    preset_d = json.loads(preset) if isinstance(preset, str) and preset else (preset or None)
    meta = {"config_hash": header.get("config_hash", ""), "git_sha": header.get("git_sha", ""),
            "recording": header.get("recording", "")}
    if header.get("source") in ("hw", "virtual"):
        from zvezda.hw.ground import HilGround

        return HilGround(anomaly_preset=preset_d or None, meta=meta)
    return GroundSegment(anomaly_preset=preset_d or None, meta=meta)


def replay_check(path: str | Path, recorded_reports: dict[str, dict[str, Any]] | None = None) -> ReplayResult:
    """Replay ``path`` through the ground stages and compare with what was recorded.

    ``recorded_reports`` (incident id -> report dict, e.g. the JSON written by ``zvezda.sim.run``)
    are also compared when given.
    """
    rp = Replayer(path)
    warnings: list[str] = []
    try:
        header = rp.header()
        rec_schema = header.get("schema_hash", "")
        cur_schema = schema_hash()
        if rec_schema and rec_schema != cur_schema:
            msg = f"schema_hash mismatch: recording {rec_schema} != current {cur_schema}"
            log.warning(msg)
            warnings.append(msg)
        ground = ground_from_header(header)
        recorded: list[dict[str, Any]] = []
        replayed: list[dict[str, Any]] = []
        n_in = 0
        last_t = 0
        for env in rp:
            last_t = env.t_aligned_us
            if is_ground_output(env):
                recorded.append(_canon(env))
                continue
            n_in += 1
            replayed += [_canon(x) for x in ground.process(env)]
        # the live run flushed the correlator at its last step; do the same
        replayed += [_canon(x) for x in ground.flush(last_t)]
    finally:
        rp.close()
    first = None
    for i, (a, b) in enumerate(zip(recorded, replayed, strict=False)):
        if a != b:
            first = i
            break
    if first is None and len(recorded) != len(replayed):
        first = min(len(recorded), len(replayed))
    detail = ""
    if first is not None:
        a = recorded[first] if first < len(recorded) else None
        b = replayed[first] if first < len(replayed) else None
        detail = f"first mismatch at output #{first}:\n recorded {a}\n replayed {b}"
    reports = {iid: ground.autopsy.get(iid, reveal=True)["report"]  # type: ignore[index]
               for iid in sorted(ground.autopsy.reports)}
    if first is None and recorded_reports is not None:
        for iid, rep in recorded_reports.items():
            if reports.get(iid) != rep:
                detail = f"report {iid} differs"
                first = -1
                break
        if set(recorded_reports) != set(reports):
            detail = f"report ids differ: {sorted(recorded_reports)} vs {sorted(reports)}"
            first = -1
    ev = [d for d in recorded if d["type"] in ("event", "incident")]
    ev2 = [d for d in replayed if d["type"] in ("event", "incident")]
    return ReplayResult(identical=first is None, n_inputs=n_in, n_recorded=len(recorded), n_replayed=len(replayed),
                        first_mismatch=first, detail=detail, reports=reports, recorded_events=ev,
                        replayed_events=ev2, warnings=warnings)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("recording", type=Path)
    ap.add_argument("--report-dir", type=Path, default=None,
                    help="directory with <incident>.json reports from zvezda.sim.run to compare too")
    a = ap.parse_args(argv)
    rec_reports = None
    if a.report_dir is not None and a.report_dir.is_dir():
        rec_reports = {p.stem: json.loads(p.read_text()) for p in sorted(a.report_dir.glob("INC-*.json"))}
    res = replay_check(a.recording, rec_reports)
    for w in res.warnings:
        print(f"WARNING: {w}", file=sys.stderr)
    print(f"inputs {res.n_inputs}, recorded ground outputs {res.n_recorded}, replayed {res.n_replayed}, "
          f"events {len(res.recorded_events)}, reports {len(res.reports)}")
    if res.identical:
        print("ZV-SYS-003 PASS: replayed ground outputs and reports are identical")
        return 0
    print("ZV-SYS-003 FAIL:", res.detail)
    return 1


if __name__ == "__main__":
    sys.exit(main())
