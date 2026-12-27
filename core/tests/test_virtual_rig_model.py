"""The emulated node without a broker (deterministic)."""
import math

import pytest

from zvezda.hw import wire
from zvezda.messages import LoadCommand, Mode, ModeChange, SourceKind, TcReport
from zvezda.virtual_rig import RigModel, load_config


def quiet_cfg():
    cfg = load_config()
    cfg["probes"] = {**cfg["probes"], "crc_fail_prob": 0.0}
    return cfg


def heartbeat(seq):
    return wire.hk(wire.HEARTBEAT_SOURCE, seq, 0, {wire.HEARTBEAT_KEY: 1})


def run(rig, seconds, *, hb=True):
    out = []
    for k in range(round(seconds * 10)):
        if hb and k % 10 == 0:
            out += rig.handle_tc(heartbeat(k))
        out += rig.step()
    return out


def tc(rig, payload, seq=1):
    return [e.payload for c, e in rig.handle_tc(wire.ground_envelope(wire.TC_SOURCE, seq, 0, payload))
            if c == "tc_ack"]


def test_telemetry_matches_the_contract():
    rig = RigModel(quiet_cfg(), seed=1)
    out = run(rig, 5)
    sources = {e.source_id for _, e in out}
    assert {"hw.probe.fpga", "hw.power.bus_5v", "hw.power.heater_1", "hw.node1", "onboard.supervisor"} <= sources
    assert "hw.power.payload" not in sources and all(e.kind is SourceKind.HW for _, e in out)
    temps = [e.payload.temp_c for _, e in out if e.type == "thermal"]
    assert all(t % 0.0625 == 0 for t in temps)
    hk = [e.payload.params for _, e in out if e.type == "housekeeping"][-1]
    assert {"mode", "arm_switch", "wifi_rssi", "heap", "uptime_s", "heater_w"} <= set(hk)
    seqs = [e.seq for _, e in out if e.source_id == "hw.probe.fpga"]
    assert seqs == list(range(len(seqs))) and rig.supervisor.mode is Mode.NOMINAL


def test_device_clock_offset_and_drift():
    rig = RigModel(quiet_cfg(), seed=1)
    a, b = rig.clock.ideal(0), rig.clock.ideal(1_000_000_000)
    assert a == 3_000_000 and b - a == pytest.approx(1_000_000_000 * (1 + 40e-6))


def test_ZV_FDIR_002_heartbeat_loss_goes_safe_and_recovers():
    rig = RigModel(quiet_cfg(), seed=1)
    run(rig, 3)
    out = run(rig, 7, hb=False)
    assert rig.supervisor.mode is Mode.SAFE
    assert any(isinstance(e.payload, ModeChange) and e.payload.to_mode is Mode.SAFE for _, e in out)
    run(rig, 1)
    stage = [r.stage for r in tc(rig, wire.hk(wire.TC_SOURCE, 1, 0, {wire.RECOVER_KEY: 1}).payload)]
    assert stage == ["ACCEPTED", "COMPLETED"] and rig.supervisor.mode is Mode.NOMINAL


def test_heater_command_arm_switch_and_stuck_heater():
    rig = RigModel(quiet_cfg(), seed=1)
    run(rig, 3)
    assert [r.stage for r in tc(rig, LoadCommand("heater_1", 1.0))] == ["ACCEPTED", "COMPLETED"]
    run(rig, 2)
    assert rig.plant.applied["heater_1"] == 1.0
    rig.inject("arm_switch", magnitude=0)
    run(rig, 1)
    assert rig.plant.applied["heater_1"] == 0.0 and rig.supervisor.commanded["heater_1"] == 0.0
    assert tc(rig, LoadCommand("heater_1", 1.0))[-1] == TcReport(1, "REJECTED", "physical arm switch is off")
    rig.inject("arm_switch", magnitude=1)
    run(rig, 1)
    assert rig.plant.applied["heater_1"] == 0.0              # re-arming never resumes heating
    rig.inject("heater_stuck_on", magnitude=4.0)
    out = run(rig, 6)
    assert rig.supervisor.mode is Mode.SAFE and rig.plant.applied["heater_1"] == 4.0
    assert any(e.type == "event" and e.payload.code == "FDIR_OVERCURRENT" for _, e in out)


def test_dropout_probe_crc_and_heatsink_faults():
    rig = RigModel(quiet_cfg(), seed=1)
    run(rig, 3)
    rig.inject("wifi_dropout", magnitude=2.0)
    assert run(rig, 1.5, hb=False) == []
    later = run(rig, 2)
    assert min(e.seq for _, e in later if e.source_id == "hw.probe.fpga") > 3      # samples 3.. were lost: the gap is visible
    assert rig.inject("heatsink_degraded", "regulator", 3.0) == "" and rig.clear("all") == ""
    assert rig.inject("gremlins") != ""
    rig.inject("probe_crc", "panel_pz")
    out = run(rig, 3)
    assert any(e.type == "thermal" and math.isnan(e.payload.temp_c) for _, e in out)
    assert "thermal.panel_pz" in rig.supervisor.isolated and rig.heater_w() == 0.0
