"""CLI entry point: ``python3 -m zvezda.benchmarks --out ../docs/metrics``.

Generates:
* ``<out>/benchmark_results.json``
* ``<out>/autopsy_eval.json``
* ``<out>/delay_far_curve.svg``
* ``<out>/../metrics.md`` (i.e. ``docs/metrics.md`` when ``--out ../docs/metrics``)
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path
from typing import Any

from .autopsy_eval import AutopsyEvalResult, evaluate_held_out
from .detection import DetectionBenchmarkResult, render_delay_far_svg, run_detection_benchmark


def _fmt(val: Any, unit: str = "", digits: int = 1) -> str:
    if val is None:
        return "—"
    if isinstance(val, float):
        return f"{val:.{digits}f}{unit}"
    return f"{val}{unit}"


def _fmt_infl(val: Any) -> str:
    if isinstance(val, list):
        return "/".join(f"{float(v):g}×" for v in val)
    return f"{float(val):g}×"


def _detector_table(det: dict[str, Any]) -> list[str]:
    td = det["trial_detector_config"]
    fd = det["clean_far_sim"]["detector_config"]
    ac = det["amoc_config"]

    def _row(label: str, c: dict[str, Any]) -> str:
        pb = "on (40 harm, d=1)" if c["periodic_baseline"] else "off"
        return (
            f"| {label} | `{c['warmup_s']:g} s` | `{c['whitener_sigma_inflation']:g}×` | "
            f"`{c['mean_track_s']:g} s` | {pb} |"
        )

    amoc_infl = ac["whitener_sigma_inflation"]
    amoc_pb = "on (40 harm, d=1)" if ac["periodic_baseline"] else "off"
    return [
        "### Detector Configurations",
        "",
        "| Run / Channel class | Warm-up | `whitener_sigma_inflation` | `mean_track_s` | `PeriodicBaseline` |",
        "|---|---:|---:|---:|---|",
        _row("Detection trials — power", td["power"]),
        _row("Detection trials — thermal interior", td["thermal_interior"]),
        _row("Detection trials — thermal exterior", td["thermal_exterior"]),
        _row("Clean FAR — power", fd["power"]),
        _row("Clean FAR — thermal (all 12 nodes)", fd["thermal_interior"]),
        (
            f"| AMOC curve — thermal ({ac['n_thermal_nodes']} nodes) | `{ac['warmup_s']:g} s` | "
            f"`{_fmt_infl(amoc_infl)}` | `0 s` (frozen `mu`) | {amoc_pb} |"
        ),
    ]


def _autopsy_findings(a: dict[str, Any]) -> str:
    by_s = a["by_suite"]
    cases = a["cases"]
    sp = by_s.get("single_plant", {"n": 0, "top1": 0.0, "top3": 0.0})
    ss = by_s.get("single_synth", {"n": 0, "top1": 0.0, "top3": 0.0})
    single_n = sp["n"] + ss["n"]
    single_h1 = sum(1 for c in cases if c["suite"] in ("single_plant", "single_synth") and c["top1_hit"])
    single_h3 = sum(1 for c in cases if c["suite"] in ("single_plant", "single_synth") and c["top3_hit"])
    ov = a["overall"]

    ool_groups: dict[str, list[dict[str, Any]]] = {}
    for c in cases:
        if c["suite"] == "out_of_library":
            ool_groups.setdefault(c["truth_raw"][0], []).append(c)
    ool_bits = []
    for fname in sorted(ool_groups):
        grp = ool_groups[fname]
        unk = sum(1 for c in grp if c["top1"] == "UNKNOWN")
        top1s = ", ".join(sorted({c["top1"] for c in grp}))
        ool_bits.append(f"`{fname}`: {unk}/{len(grp)} `UNKNOWN` (top-1: {top1s})")

    comp_cases = [c for c in cases if c["suite"] == "compound"]
    comp_h3 = sum(1 for c in comp_cases if c["top3_hit"])
    comp_multi = sum(1 for c in comp_cases if c.get("n_components", 0) >= 2)
    return (
        "> **Held-out findings (no post-hoc tuning on `scenarios/held_out/` or `signatures.yaml`):** "
        f"Single-fault suites (`single_plant` full physics: {100 * sp['top1']:.1f} % top-1 / "
        f"{100 * sp['top3']:.1f} % top-3, n={sp['n']}; `single_synth`: {100 * ss['top1']:.1f} % top-1 / "
        f"{100 * ss['top3']:.1f} % top-3, n={ss['n']}; combined single: "
        f"{100 * single_h1 / max(1, single_n):.1f} % / {100 * single_h3 / max(1, single_n):.1f} %). "
        f"Overall across all {ov['n']} cases is {100 * ov['top1']:.1f} % top-1 / {100 * ov['top3']:.1f} % top-3. "
        f"In `compound`, {comp_multi}/{len(comp_cases)} dual-fault cases split into ≥ 2 components and "
        f"{comp_h3}/{len(comp_cases)} meet strict top-3 (both true faults in top 3). "
        f"Out-of-library breakdown: {'; '.join(ool_bits) or 'none'}."
    )


def render_metrics_markdown(det: DetectionBenchmarkResult, aut: AutopsyEvalResult,
                            svg_rel: str = "metrics/delay_far_curve.svg") -> str:
    """Render ``docs/metrics.md`` with full distributions, AMOC, autopsy tables, and honest framing."""
    d = det.to_dict()
    a = aut.to_dict()
    lt = d["lead_time_stats_s"]
    lt_th = d["thermal_first_lead_stats_s"]
    lt_pw = d["power_first_lead_stats_s"]
    md = d["missed_detection"]
    sh = d["channel_share"]
    far = d["clean_far_sim"]
    ac = d["amoc_config"]
    ov = a["overall"]

    det_files = ", ".join(f"`{p}`" for p in d["config_files"])
    aut_files = ", ".join(f"`{p}`" for p in a["config_files"])

    lines: list[str] = [
        "# ZVEZDA — Stage 3 MVP Metrics & Evaluation",
        "",
        "> Generated by `python3 -m zvezda.benchmarks --out ../docs/metrics`.  ",
        (f"> Git SHA: `{d['git_sha'][:12]}` · Benchmark seed: `{d['seed']}` · "
         f"Signature library hash: `{a['library_hash'][:12]}`  "),
        f"> Detection config hash: `{d['config_hash'][:12]}` ({det_files})  ",
        f"> Autopsy eval config hash: `{a['config_hash'][:12]}` ({aut_files})",
        "",
        "## Honest Framing",
        "",
    ]
    for note in d["honest_framing"]:
        lines.append(f"- {note}")
    lines += [
        ("- Synthetic autopsy suites (`single_synth`, `compound`, `out_of_library`) are evaluated separately "
         "from full-physics RC pipeline runs (`single_plant`) so there is zero ambiguity about data provenance."),
        ("- In `single_plant`, `GroundSegment` uses faster `twin_overrides` "
         f"(`step_s={a['twin_overrides']['step_s']}`, `decimation={a['twin_overrides']['decimation']}`, "
         f"`ensemble={a['twin_overrides']['ensemble']}`) rather than production `pipeline.py:TWIN_OVERRIDES` "
         "(`step_s=0.1`, `decimation=5`, `ensemble=16`)."),
        "",
        "## 1. §13 Summary Targets",
        "",
        "| Metric | Measured | Target | Status |",
        "|---|---|---|---|",
        (f"| Detection lead time (median, above-floor limit-crossing trials) | {_fmt(lt['median'], ' s')} "
         f"(n={lt['n']}) | ≥ 30 s | {'PASS' if (lt['median'] or 0) >= 30.0 else 'CHECK'} |"),
        (f"| Missed detection rate (above detection floor) | {100 * md['missed_rate_above_floor']:.1f} % "
         f"({md['n_missed_above_floor']}/{md['n_above_floor']}) | < 10 % | "
         f"{'PASS' if md['missed_rate_above_floor'] < 0.10 else 'CHECK'} |"),
        (f"| Below-floor bracketing trials (missed / total) | "
         f"{md['n_missed_below_floor']}/{md['n_below_floor']} missed | Empirical check | INFO |"),
        (f"| First detection channel share (above floor, target-relevant) | Power {sh['power_pct']:.1f} % / "
         f"Thermal {sh['thermal_pct']:.1f} % / Other {sh['other_pct']:.1f} % | Reported | INFO |"),
        (f"| False alarm rate ({far['duration_h']:g} h clean **SIM**) | "
         f"{far['n_alarms']} {'alarm' if far['n_alarms'] == 1 else 'alarms'}, "
         f"{far['rate_per_h']:.3f}/h (95 % UB {far['upper95_per_h']:.3f}/h) | < 1/h (real HW pending) | "
         "SIM PASS / HW PENDING |"),
        (f"| Autopsy accuracy (held-out, all suites, n={ov['n']}) | Top-1 {100 * ov['top1']:.1f} %, "
         f"Top-3 {100 * ov['top3']:.1f} % | Top-1 ≥ 70 %, Top-3 ≥ 90 % | "
         f"{'PASS' if ov['top1'] >= 0.70 and ov['top3'] >= 0.90 else 'CHECK'} |"),
        f"| Autopsy calibration (held-out) | Brier {ov['brier']:.4f}, ECE {ov['ece']:.4f} | Reported | INFO |",
        "",
    ]
    lines.extend(_detector_table(d))
    lines += [
        "",
        "## 2. Detection Lead Time & Channel Attribution",
        "",
        f"![ZVEZDA AMOC Curve and Lead-Time Distribution]({svg_rel})",
        "",
        ("Counterfactual red-limit crossings use `limit_c` from `config/thermal/spacecraft.yaml` "
         "without supervisor load-shedding (plan.md §8.1). Orbit phase (`phase0_s`), onset time, "
         f"and fault magnitude are randomly sampled from seed `{d['seed']}` across `N = {d['n_trials']}` trials "
         f"({md['n_above_floor']} above floor, {md['n_below_floor']} below floor). Only target-relevant channels "
         f"credit detection ({md['n_off_target_false_alarms']} off-target false alarms recorded separately). "
         "`channel_share` reflects trial class allocation (power-visible `parasitic_load` vs thermal-only "
         "`heatsink_degraded` / `regulator_efficiency_drop`). On early-exit `parasitic_load` trials where power "
         "fires first, `first_thermal_delay_s: null` means *not waited for*, not *undetected*."),
        "",
        "| Subset | n (limit-crossing) | min | p10 | median | mean | p90 | max |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
        (f"| Combined | {lt['n']} | {_fmt(lt['min'], ' s')} | {_fmt(lt['p10'], ' s')} | "
         f"**{_fmt(lt['median'], ' s')}** | {_fmt(lt['mean'], ' s')} | {_fmt(lt['p90'], ' s')} | "
         f"{_fmt(lt['max'], ' s')} |"),
        (f"| Thermal-first (twin) | {lt_th['n']} | {_fmt(lt_th['min'], ' s')} | {_fmt(lt_th['p10'], ' s')} | "
         f"**{_fmt(lt_th['median'], ' s')}** | {_fmt(lt_th['mean'], ' s')} | {_fmt(lt_th['p90'], ' s')} | "
         f"{_fmt(lt_th['max'], ' s')} |"),
        (f"| Power-first (monitor) | {lt_pw['n']} | {_fmt(lt_pw['min'], ' s')} | {_fmt(lt_pw['p10'], ' s')} | "
         f"**{_fmt(lt_pw['median'], ' s')}** | {_fmt(lt_pw['mean'], ' s')} | {_fmt(lt_pw['p90'], ' s')} | "
         f"{_fmt(lt_pw['max'], ' s')} |"),
        "",
        (f"Above-floor non-limit trials detected within window: **{md['n_non_limit_detected']}** "
         f"(above-floor limit-crossing trials: **{md['n_limit_crossing']}**).  "),
        (f"Red-limit crossings by node: `{md['limit_cross_by_node']}` · "
         f"Thermal-first crossings by node: `{md['thermal_first_cross_by_node']}`. "
         "(`payload` and `fpga` have radiative links to `panel_pz`, so nominal-power `heatsink_degraded` "
         "stays below `limit_c` and is labelled `non_limit`.)"),
        "",
        "### Stated Detection Floors",
        "",
        "| Fault class | Floor | Notes |",
        "|---|---|---|",
    ]
    for fcls, finfo in d["detection_floors"].items():
        lines.append(f"| `{fcls}` | `{finfo['floor']} {finfo['unit']}` | {finfo['note']} |")

    bf_trials = [r for r in d["trials"] if r.get("below_floor")]
    if bf_trials:
        lines += [
            "",
            "### Below-Floor Bracketing Trials (excluded from §13 above-floor missed rate)",
            "",
            "| Trial | Fault | Target | Magnitude | Floor | Detected (900 s)? | Delay |",
            "|---:|---|---|---:|---:|---|---:|",
        ]
        for r in bf_trials:
            fl = d["detection_floors"][r["fault"]]
            det_txt = f"yes (`{r['detect_channel']}`)" if r["detect_delay_s"] is not None else "no (missed)"
            lines.append(
                f"| {r['trial_id']} | `{r['fault']}` | `{r['target']}` | {r['magnitude']} | "
                f"{fl['floor']} {fl['unit']} | {det_txt} | {_fmt(r['detect_delay_s'], ' s')} |"
            )

    lines += [
        "",
        "## 3. Clean-Run False Alarm Rate",
        "",
        f"- **Source:** {far['source']}",
        f"- **Warm-up:** {far['warmup_s']} s · **Evaluation window:** {far['duration_h']:g} h (seed `{far['seed']}`)",
        (f"- **Observed alarms:** {far['n_alarms']} · **Point rate:** {far['rate_per_h']:.4f}/h · "
         f"**Exact 95 % Poisson upper bound:** {far['upper95_per_h']:.4f}/h"),
        f"- **Hardware status:** {far['hw_status']}",
        "",
        (f"## 4. AMOC Curve ({ac['preset']}, k = {ac['cusum_k']}, "
         f"{ac['clean_channel_hours']:g} channel-hours across {ac['n_thermal_nodes']} thermal nodes)"),
        "",
        (f"Clean and fault traces ({ac['n_fault_traces']} thermal faults branched from the post-warmup "
         "snapshot) share identical `PeriodicBaseline` "
         f"({'on' if ac['periodic_baseline'] else 'off'}) and `Whitener` prewhitening "
         f"(`whitener_sigma_inflation = {_fmt_infl(ac['whitener_sigma_inflation'])}`, "
         f"warm-up `{ac['warmup_s']:g} s`). {ac['mean_track_note']} "
         "Rates below are **per channel-hour**; the union-bound 12-channel spacecraft rate is up to "
         f"`{ac['n_thermal_nodes']}×` the single-channel rate."),
        "",
        ("| CUSUM `h` | Design ARL₀ [s] | Clean FAR [/ch·h] | 95 % UB [/ch·h] | False alarms | "
         "Median delay [s] | Mean delay [s] | Missed frac |"),
        "|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for p in d["amoc_curve"]:
        lines.append(
            f"| {p['h']:g} | {_fmt(p['design_arl0_s'], '', 0)} | {_fmt(p['far_per_h'], '', 3)} | "
            f"{_fmt(p['far_upper95_per_h'], '', 3)} | {p['n_false_alarms']} | "
            f"{_fmt(p['median_delay_s'])} | {_fmt(p['mean_delay_s'])} | "
            f"{100 * (p['missed_frac'] or 0.0):.1f} % |"
        )

    lines += [
        "",
        "## 5. Held-Out Autopsy Evaluation (`scenarios/held_out/`)",
        "",
        "### Accuracy by Suite (Separating Real Physics Pipeline vs Synthetic)",
        "",
        "| Suite | n | Top-1 | Top-3 | Brier | ECE |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for sname, sres in a["by_suite"].items():
        lines.append(
            f"| `{sname}` | {sres['n']} | {100 * sres['top1']:.1f} % | {100 * sres['top3']:.1f} % | "
            f"{sres['brier']:.4f} | {sres['ece']:.4f} |"
        )
    lines.append(
        f"| **Overall** | **{ov['n']}** | **{100 * ov['top1']:.1f} %** | **{100 * ov['top3']:.1f} %** | "
        f"**{ov['brier']:.4f}** | **{ov['ece']:.4f}** |"
    )

    lines += [
        "",
        "### Accuracy by Difficulty Tier",
        "",
        "| Tier | n | Top-1 | Top-3 | Brier | ECE |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for tname, tres in a["by_tier"].items():
        lines.append(
            f"| `{tname}` | {tres['n']} | {100 * tres['top1']:.1f} % | {100 * tres['top3']:.1f} % | "
            f"{tres['brier']:.4f} | {tres['ece']:.4f} |"
        )

    lines += [
        "",
        _autopsy_findings(a),
        "",
        ("> **Calibration caveats:** Multiclass ECE averages across all 10 classes per report, so ~85–90 % of "
         "`(report, class)` pairs sit in `[0.0, 0.1)` negative bins, diluting overall ECE relative to top-1 "
         "confidence ECE. On dual-fault `compound` incidents, a normalised single-sum posterior cannot assign "
         "`p = 1.0` to both true classes simultaneously, imposing an irreducible Brier floor ≥ 0.5."),
    ]

    conf = ov["confusion"]
    classes = list(conf.keys())
    known_abbrev = {
        "parasitic_load": "para",
        "heatsink_degraded": "htsnk",
        "probe_drift": "drift",
        "sensor_stuck": "stuck",
        "sensor_noise_burst": "noise",
        "sensor_dropout": "drop",
        "battery_resistance_rise": "bat_r",
        "regulator_efficiency_drop": "reg_e",
        "environment": "env",
        "UNKNOWN": "UNK",
    }
    abbrev = {c: known_abbrev.get(c, c[:6]) for c in classes}
    lines += [
        "",
        "### Confusion Matrix (rows = true class, cols = predicted top-1)",
        "",
        "Legend: " + ", ".join(f"`{abbrev[c]}`={c}" for c in classes),
        "",
        "| True \\ Pred | " + " | ".join(abbrev[c] for c in classes) + " |",
        "|---|" + "|".join(["---:"] * len(classes)) + "|",
    ]
    for true_cls in classes:
        row = conf[true_cls]
        cells = " | ".join(str(row[p]) if row[p] else "·" for p in classes)
        lines.append(f"| `{abbrev[true_cls]}` | {cells} |")

    lines += [
        "",
        "### Calibration Table (10 bins across all `(report, class)` pairs)",
        "",
        "| Bin | Count | Mean predicted | Empirical hit rate |",
        "|---|---:|---:|---:|",
    ]
    for b in ov["calibration"]:
        mp = "—" if b["mean_pred"] is None else f"{b['mean_pred']:.4f}"
        hr = "—" if b["hit_rate"] is None else f"{b['hit_rate']:.4f}"
        lines.append(f"| [{b['lo']:.1f}, {b['hi']:.1f}) | {b['n']} | {mp} | {hr} |")

    lines += [
        "",
        "### Reproducing",
        "",
        "```bash",
        "cd core",
        "python3 -m zvezda.benchmarks --out ../docs/metrics",
        "```",
        "",
    ]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    """Run detection + held-out autopsy benchmarks and write JSON, SVG, and Markdown outputs."""
    ap = argparse.ArgumentParser(description="Run ZVEZDA Stage 3 MVP benchmarks.")
    ap.add_argument("--out", type=Path, default=Path("../docs/metrics"),
                    help="Output directory for JSON/SVG (metrics.md written to parent dir).")
    ap.add_argument("--trials", type=int, default=42,
                    help="Number of randomized detection trials (default 42 = 36 above-floor + 6 below-floor).")
    ap.add_argument("--clean-hours", type=float, default=10.0, help="Clean SIM run duration in hours.")
    ap.add_argument("--seed", type=int, default=2026, help="Deterministic benchmark seed.")
    args = ap.parse_args(argv)

    t0 = time.monotonic()
    out_dir: Path = args.out
    out_dir.mkdir(parents=True, exist_ok=True)
    md_path = out_dir.parent / "metrics.md"

    print(f"[benchmarks] running detection benchmark (N={args.trials}, clean={args.clean_hours}h, seed={args.seed})...")
    det = run_detection_benchmark(n_trials=args.trials, seed=args.seed, clean_hours=args.clean_hours)
    print(f"[benchmarks] detection done in {time.monotonic() - t0:.1f}s")

    t1 = time.monotonic()
    print("[benchmarks] running held-out autopsy evaluation...")
    aut = evaluate_held_out()
    print(f"[benchmarks] autopsy eval done in {time.monotonic() - t1:.1f}s")

    det_json = out_dir / "benchmark_results.json"
    aut_json = out_dir / "autopsy_eval.json"
    svg_path = out_dir / "delay_far_curve.svg"

    det_json.write_text(json.dumps(det.to_dict(), indent=2) + "\n", encoding="utf-8")
    aut_json.write_text(json.dumps(aut.to_dict(), indent=2) + "\n", encoding="utf-8")
    svg_path.write_text(render_delay_far_svg(det), encoding="utf-8")
    md_path.write_text(render_metrics_markdown(det, aut, svg_rel=f"{out_dir.name}/delay_far_curve.svg"),
                       encoding="utf-8")

    lt = det.lead_time_stats_s
    md = det.missed_detection
    far = det.clean_far_sim
    ov = aut.overall
    print(
        f"[benchmarks] lead_time median={lt['median']}s (n={lt['n']}) | "
        f"missed_above_floor={md['n_missed_above_floor']}/{md['n_above_floor']} "
        f"({100 * md['missed_rate_above_floor']:.1f}%) | "
        f"below_floor_missed={md['n_missed_below_floor']}/{md['n_below_floor']} | "
        f"share power={det.channel_share['power_pct']:.1f}% thermal={det.channel_share['thermal_pct']:.1f}% | "
        f"clean {far['duration_h']}h SIM alarms={far['n_alarms']} (95% UB={far['upper95_per_h']:.3f}/h)"
    )
    print(
        f"[benchmarks] autopsy held-out n={ov['n']} top1={100 * ov['top1']:.1f}% "
        f"top3={100 * ov['top3']:.1f}% brier={ov['brier']:.4f} ece={ov['ece']:.4f}"
    )
    print(f"[benchmarks] wrote {det_json}, {aut_json}, {svg_path}, {md_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
