"""Signature library loading, validation and likelihood maths."""
import math

import pytest

from zvezda.autopsy import FEATURE_NAMES, UNKNOWN, SignatureLibrary
from zvezda.autopsy.signatures import DEFAULT_LIBRARY_PATH

REQUIRED_FAULTS = {
    "parasitic_load", "heatsink_degraded", "probe_drift", "sensor_stuck", "sensor_noise_burst",
    "sensor_dropout", "battery_resistance_rise", "regulator_efficiency_drop", "environment",
}


@pytest.fixture(scope="module")
def lib():
    return SignatureLibrary.load()


def test_library_loads_all_faults(lib):
    assert DEFAULT_LIBRARY_PATH.exists()
    assert REQUIRED_FAULTS <= set(lib.faults)
    assert set(lib.features) == set(FEATURE_NAMES)
    assert len(lib.sha256) == 64
    assert lib.canonical("eclipse_exit_shock") == "environment"
    assert lib.canonical("comms_loss") == "sensor_dropout"
    assert lib.canonical("heater_stuck_on") == UNKNOWN


def test_signature_weights_normalised_and_valid(lib):
    for f in lib.faults.values():
        assert f.expect, f.fault
        for feat, w in f.expect.items():
            assert math.isclose(sum(w.values()), 1.0)
            assert set(w) <= set(lib.features[feat].values)
            assert "na" not in w
        assert f.key_features <= set(f.expect)


def test_priors_sum_to_one(lib):
    pri = lib.class_priors()
    assert math.isclose(sum(pri.values()), 1.0)
    assert math.isclose(pri[UNKNOWN], lib.model.unknown_prior)


def test_laplace_likelihood(lib):
    spec = lib.features["power_dir"]                    # 4 values
    sig = lib.faults["parasitic_load"]                  # power_dir: pos (key feature)
    a, s, ks = lib.model.alpha, lib.model.strength, lib.model.key_strength
    assert math.isclose(sig.likelihood(spec, "pos", a, s, ks), (ks + a) / (ks + 4 * a))
    assert math.isclose(sig.likelihood(spec, "neg", a, s, ks), a / (ks + 4 * a))
    total = sum(sig.likelihood(spec, v, a, s, ks) for v in spec.values)
    assert math.isclose(total, 1.0)
    # don't-care feature is flat
    sig2 = lib.faults["sensor_dropout"]
    lc = lib.features["load_change"]
    assert math.isclose(sig2.likelihood(lc, "changed", a, s, ks), 1 / len(lc.values))


def test_missing_values_are_skipped(lib):
    fv = {k: "na" for k in FEATURE_NAMES}
    fv.update(power_dir="none", thermal_dir="none", thermal_spread="none", plaus="none", noise="normal",
              load_change="none")
    ll = lib.log_likelihoods(fv)
    n_used = 6
    flat = -sum(math.log(len(lib.features[k].values)) for k in fv if fv[k] != "na")
    assert math.isclose(ll[UNKNOWN], flat)
    assert sum(1 for v in fv.values() if v != "na") == n_used


def test_validation_rejects_bad_signatures(lib):
    import yaml
    d = yaml.safe_load(DEFAULT_LIBRARY_PATH.read_text())
    d["faults"]["bad"] = {"features": {"no_such_feature": "x"}}
    with pytest.raises(ValueError):
        SignatureLibrary.from_dict(d)
    d["faults"]["bad"] = {"features": {"power_dir": "sideways"}}
    with pytest.raises(ValueError):
        SignatureLibrary.from_dict(d)
    d["faults"]["bad"] = {"features": {"order": "na"}}
    with pytest.raises(ValueError):
        SignatureLibrary.from_dict(d)


def test_topology_from_twin_config_matches_library(lib):
    from zvezda.autopsy import Topology
    path = DEFAULT_LIBRARY_PATH.parents[1] / "thermal" / "spacecraft.yaml"
    if not path.exists():
        pytest.skip("twin config not present")
    topo = Topology.from_thermal_yaml(path, base=lib.topology)
    assert topo.load_groups["bus_5v"] == lib.topology.load_groups["bus_5v"]
    assert topo.role("battery") == "battery" and topo.role("panel_pz") == "exterior"
    assert "structure" in topo.neighbours["fpga"]
    assert {"regulator", "battery"} <= topo.electrically_coupled
