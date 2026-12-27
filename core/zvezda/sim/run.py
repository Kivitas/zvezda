"""Headless SIM run: a scenario to completion as fast as possible, with recording and reports.

Usage::

    python -m zvezda.sim.run --scenario cfs1 --seed 1 --speed max \\
        --out recordings/tmp/cfs1.mcap --report-dir recordings/tmp/reports [--short-warmup]

Writes the MCAP recording, one ``<incident>.json`` + ``<incident>.md`` per incident report
(ground truth revealed, SIM only) and ``summary.json`` (detections, mode changes, truth
limit crossings, report rankings). ``--speed`` other than ``max`` paces the run at that
multiple of real time.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.messages import Event, ModeChange
from zvezda.pipeline import Pipeline
from zvezda.sim.scenario import load_scenario


def summarize(p: Pipeline) -> dict[str, Any]:
    """Measured results of a finished run (times relative to the end of the pre-roll)."""
    P = p.preroll_us

    def rel(t: int | None) -> float | None:
        return None if t is None else round((t - P) / 1e6, 3)

    det: dict[str, Any] = {}
    for e in p.detections:
        ev = e.payload
        assert isinstance(ev, Event)
        if e.t_aligned_us >= P:
            det.setdefault(ev.channel, {"t_s": rel(e.t_aligned_us), "code": ev.code,
                                        "direction": ev.data.get("direction", "")})
    modes = [{"t_s": rel(e.t_aligned_us), "from": e.payload.from_mode.value, "to": e.payload.to_mode.value,
              "reason": e.payload.reason} for e in p.events if isinstance(e.payload, ModeChange)]
    fdir = [{"t_s": rel(e.t_aligned_us), "code": e.payload.code, "channel": e.payload.channel}
            for e in p.events if isinstance(e.payload, Event) and e.payload.code.startswith("FDIR_")]
    reports = {}
    for iid, r in sorted(p.ground.autopsy.reports.items()):
        reports[iid] = {"title": r.title, "t0_s": rel(r.t0_us), "mode": [r.mode_from, r.mode_to],
                        "ranking": [[h.fault, round(h.prob, 4)] for h in r.hypotheses[:5]],
                        "ground_truth": r.ground_truth_labels or []}
    return {
        "scenario": p.scenario.id if p.scenario else "", "seed": p.seed, "preroll_s": p.preroll_s,
        "duration_s": p.scenario.duration_s if p.scenario else None, "final_mode": p.mode.value,
        "first_detection_per_channel": dict(sorted(det.items(), key=lambda kv: kv[1]["t_s"])),
        "false_alarms_before_first_fault": _pre_fault_alarms(p),
        "truth_limit_crossings": [{"t_s": rel(t), "node": n, "temp_c": round(v, 3)}
                                  for t, n, v in p.plant.limit_crossings],
        "mode_changes": modes, "fdir_events": fdir, "reports": reports,
        "recording": str(p.record_path) if p.record_path else "", "config_hash": p.config_hash,
    }


def _pre_fault_alarms(p: Pipeline) -> int:
    first_fault = next((e.t_aligned_us for e in p.events if isinstance(e.payload, Event)
                        and e.payload.code == "FAULT_INJECTED"), None)
    lim = first_fault if first_fault is not None else 1 << 62
    return sum(1 for e in p.detections if p.preroll_us <= e.t_aligned_us < lim)


def write_reports(p: Pipeline, report_dir: Path) -> list[Path]:
    """Write every incident report (JSON + markdown, ground truth revealed)."""
    report_dir.mkdir(parents=True, exist_ok=True)
    out = []
    for iid in sorted(p.ground.autopsy.reports):
        body = p.ground.autopsy.get(iid, reveal=True)
        assert body is not None
        (report_dir / f"{iid}.json").write_text(json.dumps(body["report"], indent=1, ensure_ascii=False))
        (report_dir / f"{iid}.md").write_text(body["markdown"])
        out += [report_dir / f"{iid}.json", report_dir / f"{iid}.md"]
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Run a ZVEZDA SIM scenario headless.")
    ap.add_argument("--scenario", default="cfs1")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--speed", default="max", help="'max' or a real-time multiple")
    ap.add_argument("--out", type=Path, default=None, help="MCAP path (default recordings/tmp/<scenario>.mcap)")
    ap.add_argument("--report-dir", type=Path, default=None)
    ap.add_argument("--short-warmup", action="store_true", help="5 min detector warm-up (SHORT_WARMUP_PRESET)")
    ap.add_argument("--preroll-s", type=float, default=None)
    a = ap.parse_args(argv)
    sc = load_scenario(a.scenario)
    seed = sc.seed if a.seed is None else a.seed
    out = a.out or Path("recordings/tmp") / f"{sc.id}.mcap"
    p = Pipeline(seed, sc, preroll_s=a.preroll_s, anomaly_preset=SHORT_WARMUP_PRESET if a.short_warmup else None,
                 record_path=out, run_id=out.stem)
    t0 = time.monotonic()
    speed = None if a.speed == "max" else float(a.speed)
    while not p.finished:
        p.step()
        if speed:
            lag = p.t_us / 1e6 / speed - (time.monotonic() - t0)
            if lag > 0:
                time.sleep(lag)
    wall = time.monotonic() - t0
    s = summarize(p)
    s["wall_s"] = round(wall, 2)
    if a.report_dir:
        write_reports(p, a.report_dir)
        (a.report_dir / "summary.json").write_text(json.dumps(s, indent=1, ensure_ascii=False))
    print(json.dumps({k: s[k] for k in ("scenario", "seed", "final_mode", "wall_s", "preroll_s")}))
    print("first detections:", json.dumps(s["first_detection_per_channel"]))
    print("truth limit crossings:", json.dumps(s["truth_limit_crossings"]))
    for iid, r in s["reports"].items():
        print(f"{iid}: {r['title']} | top: {r['ranking'][:3]} | truth: {r['ground_truth']}")
    print(f"recording: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
