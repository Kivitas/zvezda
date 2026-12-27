"""End to end on the virtual rig: excitation -> MCAP -> calibrate -> overlay -> calibrated twin through TVAC-lite.

The virtual rig's truth plant is perturbed from lab_rig.yaml (config/hw/virtual_rig.yaml); the
calibration only sees its telemetry. Runs are shortened (6 heater steps, one orbit compressed x6).
"""
import numpy as np
import pytest

from zvezda.calib import (
    ZV_TH_001_LIMIT_C,
    calibrate,
    design_excitation,
    evaluate,
    extract_run,
    load_calibrated,
    load_run,
    write_calibration,
    write_merged,
)
from zvezda.hw.ground import LAB_YAML
from zvezda.sim.plant import REPO_ROOT
from zvezda.tvac import TvacProfile
from zvezda.tvac.bench import VirtualBench
from zvezda.tvac.runner import run_virtual
from zvezda.twin import PowerModel, ThermalNetwork


@pytest.fixture(scope="module")
def calibrated(tmp_path_factory):
    tmp = tmp_path_factory.mktemp("calib")
    net, power = ThermalNetwork.from_yaml(LAB_YAML), PowerModel.from_yaml(LAB_YAML)
    prof = design_excitation(net, power, {"n_steps": 6, "cooldown_s": 300.0, "secondary": {"payload": [0.0, 1.5]}})
    rec = tmp / "fit.mcap"
    bench = VirtualBench(seed=5, ground=False, record_path=rec)
    done = bench.run_tcs(prof.telecommands, prof.duration_s)
    bench.close()
    assert all("COMPLETED" in stages for _, stages in done)
    run = load_run(rec, net, power)
    assert run.source["sha256"] and run.duration_s > 2700
    res = calibrate(LAB_YAML, [run])
    overlay = write_calibration(res, tmp, "test", base_path=LAB_YAML)
    return {"res": res, "overlay": overlay, "merged": write_merged(LAB_YAML, overlay, tmp / "merged.yaml"),
            "truth": bench.rig.plant, "rec": rec}


def test_overlay_cites_its_sources(calibrated):
    cfg = load_calibrated(LAB_YAML, calibrated["overlay"])
    meta = __import__("yaml").safe_load(calibrated["overlay"].read_text())["calibration"]
    assert meta["recordings"][0]["role"] == "fit" and len(meta["recordings"][0]["sha256"]) == 64
    assert meta["base"] == "config/thermal/lab_rig.yaml" and meta["git_sha"] and meta["config_hash"]
    assert meta["report"]["stats"]["n_params"] == calibrated["res"].model.p
    assert cfg["calibration"]["label"] == "test"
    # the heated plate's capacity and the probe biases come out close to the rig's hidden truth
    truth_c = next(n for n in calibrated["truth"].truth_cfg["nodes"] if n["id"] == "panel_pz")["C_j_per_k"]
    assert calibrated["res"].value("C:panel_pz") == pytest.approx(truth_c, rel=0.05)
    assert calibrated["res"].value("bias:panel_pz") == pytest.approx(calibrated["truth"].probe_bias["panel_pz"],
                                                                     abs=0.05)


def test_ZV_TH_001_calibrated_twin_tracks_virtual_rig_through_tvac_lite(calibrated):
    """Stage 2 exit: the (calibrated) lab twin tracks the rig within +-1.5 degC through a TVAC-lite orbit."""
    prof = TvacProfile.from_yaml(REPO_ROOT / "config" / "tvac" / "leo_default.yaml")
    prof.orbits = 1
    res = run_virtual(prof, seed=5, thermal_config=calibrated["merged"])
    assert res.state == "DONE" and len(res.commands) >= 3
    s = res.tracking["summary"]
    assert s["zv_th_001_pass"] and s["steady_max"] <= ZV_TH_001_LIMIT_C
    assert all(v["n_steady"] > 20 for v in res.tracking["per_node"].values())     # panel_pz: plateaus only
    assert s["abs_max"] < ZV_TH_001_LIMIT_C                    # even including the transients
    # hold-out (this TVAC run was not used for the fit): before vs after, open loop
    net, power = ThermalNetwork.from_yaml(LAB_YAML), PowerModel.from_yaml(LAB_YAML)
    hold = extract_run(res.node_envelopes, net, power)
    ev = evaluate(calibrated["res"].base_cfg, calibrated["res"].calibrated_cfg(), [hold],
                  probe_bias_c=calibrated["res"].overrides["probe_bias_c"])
    assert ev["after"]["summary"]["zv_th_001_pass"]
    # raw readings vs twin are limited by the probe biases (~0.15 degC, the twin does not apply them);
    # the calibrated model itself is at probe-noise level and clearly better than the nominal one
    corr = ev["after_bias_corrected"]["summary"]
    assert corr["rmse_max"] < 0.12 and corr["rmse_mean"] < 0.6 * ev["before"]["summary"]["rmse_mean"]
    assert np.isfinite([v["rmse"] for v in ev["after"]["per_node"].values()]).all()
