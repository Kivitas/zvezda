"""CI tests for Stage 3 benchmarks: ZV-DET-001 detection metrics and held-out autopsy eval."""
from __future__ import annotations

import json
import math

from zvezda.autopsy import UNKNOWN
from zvezda.benchmarks import evaluate_held_out, render_delay_far_svg, run_detection_benchmark
from zvezda.benchmarks.detection import DETECTION_FLOORS, build_trial_specs
from zvezda.sim.plant import REPO_ROOT

METRICS_DIR = REPO_ROOT / "docs" / "metrics"


def test_build_trial_specs_small_n_guard() -> None:
    """Small n_trials values always sum to n_trials and keep heatsink_degraded present for n >= 2."""
    s1 = build_trial_specs(n_trials=1, seed=7)
    assert len(s1) == 1
    s2 = build_trial_specs(n_trials=2, seed=7)
    assert len(s2) == 2
    assert {s.fault for s in s2} == {"parasitic_load", "heatsink_degraded"}
    s3 = build_trial_specs(n_trials=3, seed=7)
    assert len(s3) == 3
    assert {s.fault for s in s3} == {"parasitic_load", "heatsink_degraded", "regulator_efficiency_drop"}


def test_ZV_DET_001_detection_lead_time_and_far_targets() -> None:
    """ZV-DET-001: Detection meets lead time >= 30 s, missed < 10 %, channel share, and FAR/AMOC targets."""
    # Fast deterministic live slice exercising the full Plant + TwinStage + AnomalyStage stack.
    res = run_detection_benchmark(
        n_trials=12,
        seed=2026,
        clean_hours=0.25,
        h_values=(3.0, 6.0, 12.65),
        use_short_warmup_far=True,
    )
    assert res.n_trials == 12
    assert res.lead_time_stats_s["n"] >= 3
    assert float(res.lead_time_stats_s["median"]) >= 30.0
    assert res.missed_detection["missed_rate_above_floor"] < 0.10

    share = res.channel_share
    assert math.isclose(share["power_pct"] + share["thermal_pct"] + share["other_pct"], 100.0, abs_tol=0.1)
    assert share["power_pct"] > 0.0 and share["thermal_pct"] > 0.0

    # Clean FAR statistics and AMOC curve monotonicity (all 12 nodes, matching preset inflation).
    far = res.clean_far_sim
    assert far["upper95_per_h"] >= far["rate_per_h"] >= 0.0
    assert res.amoc_config["n_thermal_nodes"] == 12
    assert res.amoc_config["periodic_baseline"] is False
    assert res.amoc_config["whitener_sigma_inflation"] == [6.0, 12.0]
    pts = res.amoc_curve
    assert len(pts) == 3
    assert pts[0]["design_arl0_s"] < pts[1]["design_arl0_s"] < pts[2]["design_arl0_s"]
    assert pts[0]["far_per_h"] >= pts[1]["far_per_h"] >= pts[2]["far_per_h"]
    delays = [p["median_delay_s"] for p in pts if math.isfinite(p["median_delay_s"])]
    assert delays == sorted(delays)

    svg = render_delay_far_svg(res)
    assert svg.startswith("<svg ") and "</svg>" in svg and "AMOC Curve" in svg
    assert "channel-hour" in svg

    # Verify DETECTION_FLOORS math notes (M2).
    assert "33 %" in DETECTION_FLOORS["heatsink_degraded"]["note"]
    assert "+0.32 W" in DETECTION_FLOORS["regulator_efficiency_drop"]["note"]

    # Verify the published full benchmark artifact (>= 30 trials, >= 10 h clean SIM run).
    artifact = METRICS_DIR / "benchmark_results.json"
    assert artifact.is_file(), f"missing published benchmark artifact: {artifact}"
    pub = json.loads(artifact.read_text(encoding="utf-8"))
    assert pub["n_trials"] >= 30
    assert pub["lead_time_stats_s"]["median"] >= 30.0
    assert pub["missed_detection"]["missed_rate_above_floor"] < 0.10
    assert pub["missed_detection"]["n_below_floor"] >= 3
    # Non-regulator nodes must also appear in red-limit crossings (M6).
    assert len(pub["missed_detection"]["limit_cross_by_node"]) >= 2
    assert any(nd != "regulator" for nd in pub["missed_detection"]["thermal_first_cross_by_node"])
    assert pub["clean_far_sim"]["duration_h"] >= 10.0
    assert pub["clean_far_sim"]["rate_per_h"] < 1.0
    assert pub["clean_far_sim"]["upper95_per_h"] < 1.0
    assert pub["amoc_config"]["periodic_baseline"] is True
    assert pub["amoc_config"]["whitener_sigma_inflation"] == 2.0
    assert pub["amoc_config"]["n_thermal_nodes"] == 12
    assert pub["amoc_config"]["clean_channel_hours"] >= 120.0
    assert pub["config_files"] == ["config/thermal/spacecraft.yaml", "config/sim/plant.yaml"]
    pub_share = pub["channel_share"]
    assert math.isclose(pub_share["power_pct"] + pub_share["thermal_pct"] + pub_share["other_pct"],
                        100.0, abs_tol=0.1)
    assert (METRICS_DIR / "delay_far_curve.svg").is_file()
    assert (REPO_ROOT / "docs" / "metrics.md").is_file()


def test_autopsy_held_out_eval_targets() -> None:
    """Held-out autopsy suites meet single-fault >=70%/90%, compound/UNKNOWN exercised, calibration valid."""
    # Run the fast held-out suites (single_synth, compound, out_of_library) live in CI.
    res = evaluate_held_out(include_pipeline=False)
    ov = res.overall
    assert ov["n"] >= 25
    assert res.by_suite["single_synth"]["top1"] >= 0.70
    assert res.by_suite["single_synth"]["top3"] >= 0.90
    # Combined adversarial set includes strict dual-fault compound top-3 and out-of-library faults.
    assert ov["top1"] >= 0.70, f"top1={ov['top1']:.3f}"
    assert ov["top3"] >= 0.85, f"top3={ov['top3']:.3f}"
    assert 0.0 <= ov["brier"] <= 2.0
    assert 0.0 <= ov["ece"] <= 1.0

    # Confusion matrix includes UNKNOWN and exercises out-of-library faults.
    conf = ov["confusion"]
    assert UNKNOWN in conf
    assert sum(conf[UNKNOWN].values()) >= 3
    assert conf[UNKNOWN][UNKNOWN] >= 1

    # Calibration bins cover [0, 1] and sum over all (report, class) pairs.
    cal = ov["calibration"]
    assert len(cal) == 10 and cal[0]["lo"] == 0.0 and cal[-1]["hi"] == 1.0
    assert sum(b["n"] for b in cal) == ov["n"] * len(conf)

    # Confirm suites exercised compound and out-of-library cases.
    assert "compound" in res.by_suite and "out_of_library" in res.by_suite
    assert res.by_suite["out_of_library"]["n"] >= 3
    assert res.config_files == ["config/thermal/spacecraft.yaml", "config/autopsy/signatures.yaml"]
    assert "thermal_ar1_sigma_c" in res.perturbation_spec
    assert res.twin_overrides == {"step_s": 0.5, "decimation": 2, "ensemble": 4}

    # Verify the published full evaluation (incl. full-physics single_plant.yaml with all 8 Plant faults).
    artifact = METRICS_DIR / "autopsy_eval.json"
    assert artifact.is_file(), f"missing published autopsy artifact: {artifact}"
    pub = json.loads(artifact.read_text(encoding="utf-8"))
    assert "single_plant" in pub["by_suite"]
    sp_faults = {c["truth_raw"][0] for c in pub["cases"] if c["suite"] == "single_plant"}
    assert {"battery_resistance_rise", "regulator_efficiency_drop"} <= sp_faults
    assert pub["by_suite"]["single_plant"]["top1"] >= 0.70
    assert pub["by_suite"]["single_plant"]["top3"] >= 0.90
    assert pub["overall"]["top1"] >= 0.70
    assert pub["overall"]["top3"] >= 0.90
    assert pub["overall"]["n"] > ov["n"]
