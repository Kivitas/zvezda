"""``python -m zvezda.tvac --profile config/tvac/leo_default.yaml --source virtual|api``.

``virtual``: in-process virtual rig + HIL ground (no broker); prints twin tracking and alarms.
``api``: a running Mission Control API (``--url``), real time; for the real rig (``ZVEZDA_SOURCE=hw``).
"""
from __future__ import annotations

import argparse
import json
import sys

from zvezda.calib.metrics import ZV_TH_001_LIMIT_C

from .profile import TvacProfile
from .runner import ApiLink, run_api, run_virtual


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m zvezda.tvac", description=__doc__)
    ap.add_argument("--profile", default="config/tvac/leo_default.yaml")
    ap.add_argument("--source", choices=("virtual", "api"), default="virtual")
    ap.add_argument("--url", default="http://127.0.0.1:8000", help="API base URL (--source api)")
    ap.add_argument("--orbits", type=float, help="override the profile's number of orbits")
    ap.add_argument("--compression", type=float, help="override the time compression")
    ap.add_argument("--calib", help="calibration overlay for the ground twin (virtual)")
    ap.add_argument("--base", default=None, help="base thermal config (default config/thermal/lab_rig.yaml)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--inflation", type=float, help="thermal whitener sigma inflation (virtual, study only)")
    ap.add_argument("--record", help="MCAP file to record the virtual run to")
    ap.add_argument("--json", help="write the result as JSON here")
    ap.add_argument("--dry-run", action="store_true", help="print the heater schedule and exit")
    args = ap.parse_args(argv)
    prof = TvacProfile.from_yaml(args.profile)
    if args.orbits is not None:
        prof.orbits = args.orbits
    if args.compression is not None:
        prof = TvacProfile.from_dict({**prof.cfg, "compression": args.compression,
                                      "orbits": prof.orbits})
    print(f"TVAC-lite {prof.name}: orbit {prof.orbit.period_s:.0f} s / x{prof.compression:g} = "
          f"{prof.period_bench_s:.0f} s on the bench, {prof.orbits:g} orbits, {prof.group} max "
          f"{prof.heater_max_w} W")
    if args.dry_run:
        t, w = prof.samples()
        for a, b in zip(t, w):
            print(f"{a:8.1f} s  {b:6.3f} W{'  eclipse' if prof.in_eclipse(a) else ''}")
        return 0
    if args.source == "api":
        res = run_api(prof, ApiLink(args.url))
    else:
        cfg = None
        if args.calib:
            from zvezda.calib import write_merged
            from zvezda.hw.ground import LAB_YAML

            cfg = write_merged(args.base or LAB_YAML, args.calib)
        elif args.base:
            cfg = args.base
        res = run_virtual(prof, seed=args.seed, thermal_config=cfg, thermal_inflation=args.inflation,
                          record_path=args.record)
    print(f"final state {res.state}, {len(res.commands)} heater commands")
    for t, s, why in res.log:
        print(f"  {t:8.1f} s  {s:8s} {why}")
    if res.tracking:
        s = res.tracking["summary"]
        print(f"twin tracking: worst-node RMSE {s['rmse_max']:.3f} degC, p95 {s['p95_max']:.3f}, max {s['abs_max']:.3f}, "
              f"steady-state max {s['steady_max']} (ZV-TH-001 limit {ZV_TH_001_LIMIT_C} degC: "
              f"{'PASS' if s['zv_th_001_pass'] else 'FAIL'})")
        for nid, v in res.tracking["per_node"].items():
            print(f"  {nid:10s} rmse {v['rmse']:.3f}  max {v['max']:.3f}  steady max {v['steady_max']}")
    if res.alarms:
        a = res.alarms
        print(f"residual alarms after warm-up: {a['count']} in {a['hours']:.2f} h ({a['per_hour']:.2f}/h) "
              f"{a['by_channel']}")
    if args.json:
        with open(args.json, "w", encoding="utf-8") as f:
            json.dump(res.to_dict(), f, indent=1, default=str)
    return 0 if res.state in ("DONE", "WAIT", "RUN") else 2


if __name__ == "__main__":
    sys.exit(main())
