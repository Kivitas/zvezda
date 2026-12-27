"""Calibration overlay: merge onto the base, provenance, loaders for ThermalNetwork / TwinStage."""
import numpy as np
import pytest
import yaml

from zvezda.calib import (
    OverlayError,
    apply_overrides,
    calibrated_network,
    calibrated_twin,
    load_calibrated,
    write_merged,
    write_overlay,
)
from zvezda.calib.data import file_sha256
from zvezda.hw.ground import LAB_YAML, HilGround
from zvezda.twin import ThermalNetwork
from zvezda.twin.environment import SIGMA_SB

OVR = {"nodes": {"panel_pz": {"C_j_per_k": 175.0, "surface": {"area_m2": 0.07}}},
       "links": [{"a": "structure", "b": "panel_pz", "G_w_per_k": 0.2}],         # reversed pair order
       "radiative": [{"a": "panel_pz", "b": "fpga", "r_w_per_k4": 1e-10}],
       "environment": {"mounts": {"structure": 0.8}},
       "uncertainty": {"c_rel": 0.03},
       "probe_bias_c": {"panel_pz": 0.1}}


def test_apply_overrides_merges_and_keeps_the_rest():
    with open(LAB_YAML, encoding="utf-8") as f:
        base = yaml.safe_load(f)
    cfg = apply_overrides(base, OVR)
    net, net0 = ThermalNetwork.from_dict(cfg), ThermalNetwork.from_dict(base)
    nd = net.node("panel_pz")
    assert nd.C_j_per_k == 175.0 and nd.area_m2 == 0.07 and nd.emissivity == 0.85
    assert net.G[[(lk.a, lk.b) for lk in net.links].index(("panel_pz", "structure"))] == 0.2
    assert net.R[0] == 1e-10 and net0.R[0] == pytest.approx(SIGMA_SB * 0.01 * 0.6)
    assert net.environment.mounts == {"structure": 0.8} and net.environment.h_w_m2k == 7.0
    assert net.uncertainty.c_rel == 0.03 and net.uncertainty.g_rel == net0.uncertainty.g_rel
    assert net.node("fpga") == net0.node("fpga") and cfg["calibration_info"]["probe_bias_c"] == {"panel_pz": 0.1}
    assert base["nodes"][8]["C_j_per_k"] == 150.0                            # base untouched


@pytest.mark.parametrize("bad", [{"nodes": {"nope": {"C_j_per_k": 1.0}}},
                                 {"links": [{"a": "fpga", "b": "radio", "G_w_per_k": 1.0}]},
                                 {"environment": {"mounts": {"nope": 1.0}}},
                                 {"colour": "red"}])
def test_overlay_typos_raise(bad):
    with pytest.raises(OverlayError):
        apply_overrides({"nodes": [{"id": "fpga", "C_j_per_k": 1.0}, {"id": "radio", "C_j_per_k": 1.0}],
                         "links": []}, bad)


def test_load_calibrated_files_twin_and_hilground(tmp_path):
    path = write_overlay(tmp_path / "lab_rig.test.yaml",
                         {"label": "test", "base_sha256": file_sha256(LAB_YAML)}, OVR)
    cfg = load_calibrated(LAB_YAML, path)
    assert cfg["calibration"]["label"] == "test" and cfg["calibration"]["overlay_sha256"] == file_sha256(path)
    assert calibrated_network(LAB_YAML, path).node("panel_pz").C_j_per_k == 175.0
    twin = calibrated_twin(LAB_YAML, path, ensemble=2)
    assert twin.net.node("panel_pz").C_j_per_k == 175.0 and twin.ensemble == 2 and twin.decimation == 1
    merged = write_merged(LAB_YAML, path, tmp_path / "merged.yaml")
    g = HilGround(merged)                                    # code that takes a config path works unchanged
    assert g.twin.net.node("panel_pz").C_j_per_k == 175.0
    assert load_calibrated(LAB_YAML, None) == yaml.safe_load(LAB_YAML.read_text())
    # an overlay fitted on another base warns (strict: raises)
    other = write_overlay(tmp_path / "lab_rig.other.yaml", {"label": "x", "base_sha256": "0" * 64}, {})
    with pytest.warns(UserWarning):
        load_calibrated(LAB_YAML, other)
    with pytest.raises(OverlayError):
        load_calibrated(LAB_YAML, other, strict=True)
    assert np.isfinite(list(twin.temps_c().values())).all()
