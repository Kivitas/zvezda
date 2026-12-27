"""Lab-rig calibration CLI (docs/calibration.md).

    python -m zvezda.calib design [--config config/calib/excitation_default.yaml] [--out PROFILE.yaml]
    python -m zvezda.calib run --profile PROFILE.yaml --source virtual --record recordings/calib/fit.mcap
    python -m zvezda.calib run --profile PROFILE.yaml --source api --url http://127.0.0.1:8000
    python -m zvezda.calib fit --fit FIT.mcap [FIT2.mcap ...] --holdout HOLD.mcap --label 20261227
    python -m zvezda.calib demo [--seed 1] [--perturbation default|wide]   # whole loop on the virtual rig
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

from zvezda.sim.plant import REPO_ROOT
from zvezda.twin import PowerModel, ThermalNetwork

from .data import load_run
from .excitation import ExcitationProfile, design_excitation, load_design_config
from .fit import calibrate, write_calibration

LAB_YAML = REPO_ROOT / "config" / "thermal" / "lab_rig.yaml"
DESIGN_YAML = REPO_ROOT / "config" / "calib" / "excitation_default.yaml"
CALIB_DIR = REPO_ROOT / "config" / "calib"
#: Truth perturbation for the "wide" demo: the lab config's own prior uncertainty (a first-build rig).
WIDE_PERTURBATION = {"c_rel": 0.10, "g_rel": 0.15, "env_rel": 0.15, "rad_rel": 0.10}


def _net(base: str | Path) -> tuple[ThermalNetwork, PowerModel]:
    return ThermalNetwork.from_yaml(base), PowerModel.from_yaml(base)


def cmd_design(a: argparse.Namespace) -> int:
    net, power = _net(a.base)
    cfg = load_design_config(a.config) if a.config else {}
    if a.seed is not None:
        cfg["seed"] = a.seed
    prof = design_excitation(net, power, cfg)
    out = prof.write(a.out)
    print(f"wrote {out}: {len(prof.telecommands)} telecommands over {prof.duration_s:.0f} s; heater safe max "
          f"{prof.heater_safe_max_w:.2f} W, tau(heated) {prof.tau_heated_s:.0f} s, dwell {prof.dwell_s:.0f} s")
    print("predicted max:", {k: round(v, 1) for k, v in prof.predicted_max_c.items()})
    return 0


def cmd_run(a: argparse.Namespace) -> int:
    prof = ExcitationProfile.read(a.profile)
    if a.source == "virtual":
        from zvezda.tvac.bench import VirtualBench

        bench = VirtualBench(seed=a.seed, ground=False, record_path=a.record,
                             record_meta={"excitation_profile": str(a.profile)})
        done = bench.run_tcs(prof.telecommands, prof.duration_s)
        bench.close()
        bad = [d for d in done if "COMPLETED" not in d[1]]
        print(f"ran {len(done)} telecommands on the virtual rig ({len(bad)} not completed); recorded {a.record}")
        return 1 if bad else 0
    from zvezda.tvac.runner import ApiLink

    link = ApiLink(a.url)
    t0 = time.monotonic()
    try:
        for tc in prof.telecommands:
            while time.monotonic() - t0 < tc.t_s:
                st = link.status()
                if st.mode in ("SAFE", "SURVIVAL") or not st.arm_switch:
                    print(f"node {st.mode}, ARM {'on' if st.arm_switch else 'off'}: calibration run stopped")
                    return 2
                time.sleep(1.0)
            print(f"{time.monotonic() - t0:8.1f} s {tc.command} {tc.args}: {link.set_load(**tc.args)}")
        while time.monotonic() - t0 < prof.duration_s:
            time.sleep(1.0)
    finally:
        link.set_load(str(prof.design.get("heater_group", "heater_1")), 0.0)
    print("done: the API recorded the run under recordings/tmp/ (see GET /api/health run_id)")
    return 0


def cmd_fit(a: argparse.Namespace) -> int:
    net, power = _net(a.base)
    kw: dict[str, Any] = {"dt_s": a.dt}
    fit_runs = [load_run(p, net, power, **kw) for p in a.fit]
    hold = [load_run(p, net, power, **kw) for p in (a.holdout or [])]
    fams = {"bias": not a.no_bias, "room": a.fit_room}
    res = calibrate(a.base, fit_runs, hold, fit=fams, sigma_y_c=a.sigma_y, init=a.init)
    out = write_calibration(res, a.out_dir, a.label, base_path=a.base)
    md = res.to_markdown()
    print(md)
    if a.report:
        Path(a.report).write_text(md, encoding="utf-8")
    print(f"wrote {out}")
    return 0


def run_demo(seed: int = 1, perturbation: str = "default", tvac_orbits: float = 3.0,
             inflations: tuple[float, ...] = (12.0, 6.0, 4.0, 3.0, 2.0), out_dir: Path | None = None,
             fa_orbits: float = 6.0, label: str | None = None, fa_settle_s: float = 1800.0) -> dict[str, Any]:
    """The whole Stage 2 calibration loop on the virtual rig; returns the numbers (see docs/calibration.md)."""
    from zvezda.tvac import TvacProfile
    from zvezda.tvac.bench import VirtualBench
    from zvezda.tvac.runner import run_virtual
    from zvezda.virtual_rig import load_config

    from .overlay import write_merged

    out_dir = Path(out_dir or REPO_ROOT / "recordings" / "calib_demo")
    out_dir.mkdir(parents=True, exist_ok=True)
    rig_cfg = load_config()
    if perturbation == "wide":
        rig_cfg["perturbation"] = {**rig_cfg["perturbation"], **WIDE_PERTURBATION}
    net, power = _net(LAB_YAML)
    design = load_design_config(DESIGN_YAML)
    prof = design_excitation(net, power, design)
    hold_prof = design_excitation(net, power, {**design, "seed": int(design.get("seed", 1)) + 6, "n_steps": 6})
    paths = {}
    for name, p in (("fit", prof), ("holdout", hold_prof)):
        path = out_dir / f"{name}.seed{seed}.{perturbation}.mcap"
        bench = VirtualBench(seed=seed, ground=False, rig_cfg=rig_cfg, record_path=path)
        bench.run_tcs(p.telecommands, p.duration_s)
        bench.close()
        paths[name] = path
    fit_run = load_run(paths["fit"], net, power)
    hold_run = load_run(paths["holdout"], net, power)
    res = calibrate(LAB_YAML, [fit_run], [hold_run])
    overlay = write_calibration(res, CALIB_DIR if label else out_dir, label or f"virtual-seed{seed}-{perturbation}",
                                base_path=LAB_YAML)
    merged = write_merged(LAB_YAML, overlay, out_dir / f"lab_rig.merged.seed{seed}.{perturbation}.yaml")
    tv = TvacProfile.from_yaml(REPO_ROOT / "config" / "tvac" / "leo_default.yaml")
    tv.orbits = tvac_orbits
    tvac = {}
    for name, cfg in (("before", None), ("after", merged)):
        r = run_virtual(tv, seed=seed, thermal_config=cfg, rig_cfg=rig_cfg)
        tvac[name] = {"state": r.state, "n_commands": len(r.commands), "summary": r.tracking["summary"],
                      "rmse_c": {k: round(v["rmse"], 3) for k, v in r.tracking["per_node"].items()},
                      "steady_max_c": {k: v["steady_max"] for k, v in r.tracking["per_node"].items()},
                      "alarms": r.alarms}
    fa_prof = TvacProfile.from_yaml(REPO_ROOT / "config" / "tvac" / "leo_default.yaml")
    fa_prof.orbits = fa_orbits
    bias = res.overrides.get("probe_bias_c") or {}
    fa: dict[str, Any] = {}
    for twin_name, cfg, b in (("uncalibrated", None, None), ("calibrated", merged, None),
                              ("calibrated+bias", merged, bias)):
        for infl in inflations:
            r = run_virtual(fa_prof, seed=seed, thermal_config=cfg, rig_cfg=rig_cfg, thermal_inflation=infl,
                            settle_s=fa_settle_s, probe_bias_c=b)
            fa[f"{twin_name}@{infl:g}"] = {k: r.alarms[k] for k in ("count", "per_hour", "hours", "by_channel")}
            fa[f"{twin_name}@{infl:g}"]["tracking_rmse_max"] = r.tracking["summary"]["rmse_max"]
    return {"overlay": str(overlay), "recordings": {k: str(v) for k, v in paths.items()},
            "excitation": {"duration_s": prof.duration_s, "n_tc": len(prof.telecommands),
                           "heater_safe_max_w": prof.heater_safe_max_w},
            "fit_report_md": res.to_markdown(), "holdout": {k: v["summary"] for k, v in res.holdout.items()},
            "holdout_rmse_c": {k: {n: round(d["rmse"], 3) for n, d in v["per_node"].items()}
                               for k, v in res.holdout.items()},
            "tvac": tvac, "false_alarms": fa}


def cmd_demo(a: argparse.Namespace) -> int:
    out = run_demo(seed=a.seed, perturbation=a.perturbation, tvac_orbits=a.orbits,
                   inflations=tuple(a.inflations), fa_orbits=a.fa_orbits, label=a.label)
    print(out.pop("fit_report_md"))
    print(json.dumps(out, indent=1, default=str))
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m zvezda.calib", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("design", help="design the excitation (calibration) profile")
    d.add_argument("--base", default=str(LAB_YAML))
    d.add_argument("--config", default=str(DESIGN_YAML))
    d.add_argument("--seed", type=int)
    d.add_argument("--out", default=str(CALIB_DIR / "excitation_lab_rig.yaml"))
    d.set_defaults(fn=cmd_design)
    r = sub.add_parser("run", help="play an excitation profile on the rig")
    r.add_argument("--profile", default=str(CALIB_DIR / "excitation_lab_rig.yaml"))
    r.add_argument("--source", choices=("virtual", "api"), default="virtual")
    r.add_argument("--url", default="http://127.0.0.1:8000")
    r.add_argument("--seed", type=int, default=1)
    r.add_argument("--record", default=str(REPO_ROOT / "recordings" / "calib" / "fit.mcap"))
    r.set_defaults(fn=cmd_run)
    f = sub.add_parser("fit", help="fit the lab network to recordings and write the overlay")
    f.add_argument("--base", default=str(LAB_YAML))
    f.add_argument("--fit", nargs="+", required=True)
    f.add_argument("--holdout", nargs="*")
    f.add_argument("--label", help="overlay label (default: UTC date)")
    f.add_argument("--out-dir", default=str(CALIB_DIR))
    f.add_argument("--dt", type=float, default=1.0, help="fit grid step (s)")
    f.add_argument("--sigma-y", type=float, default=0.1, help="probe noise used to weight the fit (degC)")
    f.add_argument("--init", choices=("auto", "room", "measured"), default="auto")
    f.add_argument("--no-bias", action="store_true", help="do not fit probe biases")
    f.add_argument("--fit-room", action="store_true", help="fit a room-temperature offset")
    f.add_argument("--report", help="also write the markdown report here")
    f.set_defaults(fn=cmd_fit)
    m = sub.add_parser("demo", help="end-to-end on the virtual rig")
    m.add_argument("--seed", type=int, default=1)
    m.add_argument("--perturbation", choices=("default", "wide"), default="default")
    m.add_argument("--orbits", type=float, default=3.0)
    m.add_argument("--fa-orbits", type=float, default=6.0)
    m.add_argument("--inflations", type=float, nargs="*", default=[12.0, 6.0, 4.0, 3.0, 2.0])
    m.add_argument("--label", help="write the overlay to config/calib/lab_rig.<label>.yaml")
    m.set_defaults(fn=cmd_demo)
    a = ap.parse_args(argv)
    return int(a.fn(a))


if __name__ == "__main__":
    sys.exit(main())
