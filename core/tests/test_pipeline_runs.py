"""Pipeline integration: determinism, replay (ZV-SYS-003), detection + autopsy, CFS-1, host loss."""
import dataclasses

import pytest

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.messages import Event, Mode, ModeChange
from zvezda.pipeline import GroundSegment, Pipeline, is_ground_output
from zvezda.record import Replayer
from zvezda.sim import Scenario, load_scenario
from zvezda.sim.replay import replay_check
from zvezda.sim.run import summarize

SHORT = SHORT_WARMUP_PRESET


def _mini() -> Scenario:
    return Scenario.from_dict({"id": "mini", "duration_s": 90, "events": [
        {"t_s": 5, "action": "inject", "fault": "parasitic_load", "target": "bus_5v", "magnitude": 0.8},
        {"t_s": 5, "action": "inject", "fault": "sensor_stuck", "target": "mcu"},
        {"t_s": 20, "action": "set_load", "group": "payload", "power_w": 1.0}]})


def _run(seed: int, sc: Scenario, **kw) -> Pipeline:
    p = Pipeline(seed, sc, anomaly_preset=SHORT, **kw)
    p.run()
    return p


def test_pipeline_is_deterministic_given_seed_and_scenario():
    a, b = _run(4, _mini(), preroll_s=30), _run(4, _mini(), preroll_s=30)
    ev_a = [e.to_dict() for e in a.events]
    assert ev_a == [e.to_dict() for e in b.events]
    codes = {e["payload"].get("code") for e in ev_a if e["type"] == "event"}
    assert {"FAULT_INJECTED", "FDIR_OVERCURRENT"} <= codes
    assert a.mode is Mode.SAFE
    c = _run(5, _mini(), preroll_s=30)
    assert [e.to_dict() for e in c.events] != ev_a


def test_ZV_FDIR_002_host_heartbeat_loss_goes_safe_in_pipeline():
    p = Pipeline(1, None, anomaly_preset=SHORT, preroll_s=0)
    p.run_until(20_000_000)
    assert p.mode is Mode.NOMINAL
    p.heartbeat = False
    p.run_until(30_000_000)
    modes = [(e.t_aligned_us, e.payload.to_mode) for e in p.events if isinstance(e.payload, ModeChange)]
    t_safe = next(t for t, m in modes if m is Mode.SAFE)
    assert 25_000_000 <= t_safe <= 26_100_000                      # last heartbeat at 20 s, timeout 5 s


@pytest.fixture(scope="module")
def cfs1_run(tmp_path_factory):
    path = tmp_path_factory.mktemp("rec") / "cfs1.mcap"
    p = _run(1, load_scenario("cfs1"), record_path=path)
    return p, path


def test_cfs1_reaches_safe_and_produces_incident_report(cfs1_run):
    p, _ = cfs1_run
    assert p.mode is Mode.SAFE
    to_safe = [e for e in p.events if isinstance(e.payload, ModeChange) and e.payload.to_mode is Mode.SAFE]
    assert to_safe and to_safe[0].t_aligned_us >= p.preroll_us + 120_000_000      # after the parasitic load
    reps = p.ground.autopsy.reports
    assert len(reps) >= 1
    r = next(iter(reps.values()))
    assert r.hypotheses and r.config_hash == p.config_hash and r.recording == "cfs1.mcap"
    assert any(x.get("kind") == "fdir" for x in r.timeline)
    hidden = p.ground.autopsy.get(r.incident_id)
    shown = p.ground.autopsy.get(r.incident_id, reveal=True)
    assert "ground_truth" not in hidden["report"] and "GROUND TRUTH" not in hidden["markdown"]
    assert "parasitic_load" in shown["report"]["ground_truth"]["labels"]
    notices = [e for e in p.events if e.type == "incident"]
    assert notices and notices[-1].payload.incident_id in reps


def test_ZV_SYS_003_replay_gives_identical_events_and_reports(cfs1_run):
    p, path = cfs1_run
    recorded = {iid: p.ground.autopsy.get(iid, reveal=True)["report"] for iid in p.ground.autopsy.reports}
    res = replay_check(path, recorded)
    assert res.identical, res.detail
    assert res.n_recorded == res.n_replayed > 1000
    assert res.recorded_events == res.replayed_events and res.recorded_events


def test_recording_holds_inputs_and_ground_outputs(cfs1_run):
    _, path = cfs1_run
    with Replayer(path) as rp:
        header = rp.header()
        envs = list(rp)
    srcs = {e.source_id for e in envs}
    assert {"ground.twin", "ground.anomaly", "ground.incident", "ground.autopsy"} <= srcs
    assert {"sim.ir_array", "onboard.supervisor", "onboard.tc", "ground.heartbeat"} <= srcs
    assert header["seed"] == 1 and header["scenario"] == "cfs1" and header["config_hash"]
    assert envs[0].t_aligned_us == 0                       # the pre-roll is recorded too
    assert {is_ground_output(e) for e in envs if e.source_id.startswith("sim.")} == {False}


@pytest.fixture(scope="module")
def parasitic_run():
    sc = dataclasses.replace(load_scenario("parasitic_load"), duration_s=600)
    return _run(1, sc)


def test_parasitic_load_detected_before_limit_and_autopsy_ranks_it_first(parasitic_run):
    p = parasitic_run
    t_inj = p.preroll_us + 120_000_000
    s = summarize(p)
    assert s["false_alarms_before_first_fault"] == 0
    det = [e for e in p.detections if e.t_aligned_us >= p.preroll_us]
    assert det, "no detection"
    first = det[0]
    assert first.payload.channel == "power.bus_5v"
    assert first.t_aligned_us - t_inj <= 5_000_000                       # L3 power residual within 5 s
    cross = [t for t, n, _ in p.plant.limit_crossings]
    assert all(first.t_aligned_us < t for t in cross)                    # before any node limit is crossed
    assert not any(isinstance(e.payload, Event) and e.payload.code == "FDIR_OVERCURRENT" for e in p.events)
    assert p.mode is Mode.NOMINAL                                         # below the onboard margin: L3 only
    reports = list(p.ground.autopsy.reports.values())
    main = next(r for r in reports if "power.bus_5v" in {ch for c in r.components for ch in c["channels"]})
    assert main.hypotheses[0].fault == "parasitic_load", main.ranked[:3]
    assert main.hypotheses[0].prob > 0.5
    limit_line = [x for x in main.timeline if x["kind"] == "limit"]
    assert limit_line and "would not have fired" in limit_line[0]["text"]


def test_ground_segment_reset_is_clean():
    g = GroundSegment(anomaly_preset=SHORT)
    g.reset()
    assert g.autopsy.reports == {} and g.correlator.open_incidents == []


def test_residual_config_orbit_baseline_and_short_fallback():
    from zvezda.pipeline import residual_config
    from zvezda.sim.plant import SPACECRAFT_YAML
    from zvezda.twin import PowerModel, ThermalNetwork

    net, power = ThermalNetwork.from_yaml(SPACECRAFT_YAML), PowerModel.from_yaml(SPACECRAFT_YAML)
    full = residual_config(net, power)
    assert full["thermal.fpga"]["baseline_period_s"] == net.environment.period_s
    assert full["thermal.fpga"]["whitener_sigma_inflation"] == 2.0
    assert "thermal.battery@ir_array" in full and full["power.bus_5v"] == {}
    short = residual_config(net, power, SHORT)
    assert "baseline_period_s" not in short["thermal.fpga"]
    assert short["thermal.fpga"]["whitener_sigma_inflation"] == 6.0
    assert short["thermal.panel_pz"]["whitener_sigma_inflation"] == 12.0
    g = GroundSegment()
    assert g.warmup_s == net.environment.period_s + 1800.0


def test_cfs1_fdir_events_join_incidents_and_fault_markers_never_do(cfs1_run):
    p, _ = cfs1_run
    closed = p.ground.correlator.closed
    codes = [c for inc in closed for c in inc["event_codes"]]
    assert any(c.startswith("FDIR_") for c in codes)
    assert not any(c.startswith(("FAULT_", "INCIDENT_")) for c in codes)
    assert all(not inc["first_code"].startswith("FDIR_") for inc in closed)   # FDIR never opens one


def test_regulator_is_heated_by_every_regulated_rail_for_twin_and_supervisor():
    from zvezda.fdir import Supervisor
    from zvezda.sim.plant import SPACECRAFT_YAML
    from zvezda.twin import PowerModel

    sup = Supervisor.from_config(SPACECRAFT_YAML)
    pm = PowerModel.from_yaml(SPACECRAFT_YAML)
    regulated = sorted(g for g, lg in pm.groups.items() if lg.regulated)
    assert sup.heating_groups("regulator") == regulated
    heat = pm.node_heat_w({"bus_5v": 2.0})
    assert heat["regulator"] == pytest.approx(2.0 * (1 / pm.regulator_efficiency - 1))   # loss only, no share
