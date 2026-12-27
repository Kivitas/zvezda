"""Telecommand service: two-step commanding, interlocks, reports."""
import pytest

from zvezda.fdir import Supervisor
from zvezda.messages import (
    Envelope,
    Event,
    LoadCommand,
    Mode,
    SourceKind,
    TcReport,
    ThermalReading,
)
from zvezda.tc import TcService

S = 1_000_000


def make(**kw):
    sup = Supervisor.from_config()
    sup.tick(0)
    return sup, TcService(sup, **kw)


def stages(out):
    return [e.payload.stage for e in out if isinstance(e.payload, TcReport)]


def loads(out):
    return {e.payload.group: e.payload.power_w for e in out if isinstance(e.payload, LoadCommand)}


def test_ZV_CMD_010_non_hazardous_runs_immediately():
    _, tc = make()
    tc_id, out = tc.submit("SET_LOAD", {"group": "payload", "power_w": 1.0}, S)
    assert tc_id == 1 and stages(out) == ["ACCEPTED", "STARTED", "COMPLETED"]
    assert loads(out) == {"payload": 1.0}


def test_ZV_CMD_001_hazardous_needs_arm_then_execute():
    _, tc = make()
    _, out = tc.submit("HEATER_ENABLE", {"on": True}, S)
    assert stages(out) == ["REJECTED"] and loads(out) == {}
    tc_id, out = tc.submit("HEATER_ENABLE", {"on": True}, S, step="arm")
    assert stages(out) == ["ARMED"] and loads(out) == {}
    same_id, out = tc.submit("HEATER_ENABLE", {"tc_id": tc_id}, 2 * S)
    assert same_id == tc_id and loads(out) == {"heater_1": 1.0}
    assert stages(out) == ["ACCEPTED", "STARTED", "COMPLETED"]
    assert stages(tc.execute(tc_id, 3 * S)) == ["REJECTED"]  # single use


def test_ZV_CMD_001_arm_expires_after_10s():
    sup, tc = make()
    for late, expected in ((10 * S, "COMPLETED"), (10 * S + 1, "EXPIRED")):
        sup.reset()
        tc.reset()
        tc_id, _ = tc.submit("HEATER_ENABLE", {"on": True}, 0, step="arm")
        sup.rules["heartbeat"]["timeout_s"] = 100.0
        assert stages(tc.execute(tc_id, late))[-1] == expected
    tc.submit("HEATER_ENABLE", {"on": True}, 20 * S, step="arm")
    assert stages(tc.tick(31 * S)) == ["EXPIRED"]


def test_ZV_CMD_001_high_load_is_hazardous_and_execute_by_same_args():
    _, tc = make()
    args = {"group": "payload", "power_w": 3.0}
    assert stages(tc.submit("SET_LOAD", args, S)[1]) == ["REJECTED"]
    tc.submit("SET_LOAD", args, S, step="arm")
    assert loads(tc.submit("SET_LOAD", args, S)[1]) == {"payload": 3.0}


def test_ZV_CMD_001_arm_switch_interlock_for_hardware():
    _, tc = make()
    args = {"fault": "parasitic", "target": "hw:bus_5v", "magnitude": 1.0}
    assert stages(tc.submit("FAULT_INJECT", args, S, step="arm")[1]) == ["REJECTED"]
    tc.arm_switch_on = True
    tc_id, _ = tc.submit("FAULT_INJECT", args, S, step="arm")
    tc.arm_switch_on = False
    assert stages(tc.execute(tc_id, 2 * S)) == ["REJECTED"]  # rechecked at execution
    tc.arm_switch_on = True
    tc_id, _ = tc.submit("FAULT_INJECT", args, 2 * S, step="arm")
    codes = [e.payload.code for e in tc.execute(tc_id, 3 * S) if isinstance(e.payload, Event)]
    assert codes == ["FAULT_INJECTED"]


def test_ZV_CMD_011_sim_fault_inject_and_clear_are_direct():
    _, tc = make()
    args = {"fault": "parasitic", "target": "bus_5v", "magnitude": 1}
    assert stages(tc.submit("FAULT_INJECT", args, S)[1])[-1] == "COMPLETED"
    assert stages(tc.submit("FAULT_CLEAR", {"fault": "parasitic"}, S)[1])[-1] == "COMPLETED"


def test_ZV_CMD_001_shed_group_rejected_in_safe_and_armed_command_rechecked():
    sup, tc = make()
    tc_id, _ = tc.submit("HEATER_ENABLE", {"on": True}, S, step="arm")
    out = tc.execute(tc_id, 7 * S)  # host lost meanwhile -> SAFE
    assert sup.mode is Mode.SAFE and stages(out) == ["REJECTED"] and loads(out)["heater_1"] == 0.0
    _, out = tc.submit("SET_LOAD", {"group": "payload", "power_w": 1.0}, 8 * S)
    assert stages(out) == ["REJECTED"] and loads(out) == {}
    assert stages(tc.submit("HEATER_ENABLE", {"on": False}, 8 * S)[1])[-1] == "COMPLETED"


def test_ZV_CMD_012_survival_accepts_only_mode_recover():
    sup = Supervisor.from_config(self_test_ok=False)
    sup.tick(0)
    tc = TcService(sup)
    assert stages(tc.submit("FAULT_CLEAR", {"fault": "x"}, S)[1]) == ["REJECTED"]
    assert stages(tc.submit("MODE_RECOVER", {}, S)[1]) == ["ACCEPTED", "STARTED", "COMPLETED"]
    assert sup.mode is Mode.NOMINAL


def test_ZV_FDIR_021_recovery_by_telecommand_only_when_no_breach():
    sup, tc = make()
    assert stages(tc.submit("MODE_RECOVER", {}, 1)[1]) == ["REJECTED"]
    def read(t, c):
        sup.process(Envelope("sim", SourceKind.SIM, 0, t, ThermalReading("radio", c)))

    read(S, 75.0)   # first sample above red trips at once (fail-safe)
    assert stages(tc.submit("MODE_RECOVER", {}, 2 * S)[1]) == ["REJECTED"]
    read(20 * S, 40.0)   # plausible cooling rate (< max_rate_c_per_s): source stays trusted
    assert not sup.isolated
    assert stages(tc.submit("MODE_RECOVER", {}, 21 * S)[1])[-1] == "COMPLETED"
    assert sup.mode is Mode.NOMINAL


@pytest.mark.parametrize("command,args", [
    ("NOPE", {}),
    ("SET_LOAD", {"group": "nope", "power_w": 1.0}),
    ("SET_LOAD", {"group": "payload", "power_w": float("nan")}),
    ("SET_LOAD", {"group": "payload", "power_w": -1.0}),
    ("SET_LOAD", {"group": "payload"}),
    ("HEATER_ENABLE", {"on": "yes"}),
])
def test_ZV_CMD_013_malformed_commands_rejected(command, args):
    _, tc = make()
    for step in ("arm", "execute"):
        assert stages(tc.submit(command, args, S, step=step)[1]) == ["REJECTED"]


def test_ZV_CMD_014_deterministic_ids_and_reports():
    def run():
        _, tc = make()
        out = []
        ids = []
        for i in range(3):
            tc_id, envs = tc.submit("SET_LOAD", {"group": "payload", "power_w": 0.5}, i * S)
            ids.append(tc_id)
            out += envs
        return ids, out

    a, b = run(), run()
    assert a == b and a[0] == [1, 2, 3]


def test_ZV_CMD_015_arm_is_honoured_for_non_hazardous_commands():
    _, tc = make()
    args = {"group": "payload", "power_w": 1.0}
    tc_id, out = tc.submit("SET_LOAD", args, S, step="arm")
    assert stages(out) == ["ARMED"] and loads(out) == {}
    _, out = tc.submit("SET_LOAD", {"tc_id": tc_id}, 2 * S)
    assert stages(out) == ["ACCEPTED", "STARTED", "COMPLETED"] and loads(out) == {"payload": 1.0}
    tc_id, _ = tc.submit("FAULT_CLEAR", {"fault": "x"}, 3 * S, step="arm")
    assert stages(tc.tick(14 * S)) == ["EXPIRED"]


def test_ZV_CMD_001_hardware_mode_every_load_and_fault_command_needs_arm_switch():
    sup, tc = make(hardware_mode=True)
    sup.rules["heartbeat"]["timeout_s"] = 1e3
    for cmd, args in (("SET_LOAD", {"group": "payload", "power_w": 1.8}),
                      ("SET_LOAD", {"group": "bus_5v", "power_w": 2.5}),
                      ("FAULT_CLEAR", {"fault": "x"})):
        _, out = tc.submit(cmd, args, S)
        assert stages(out) == ["REJECTED"] and loads(out) == {}, cmd
        assert "arm switch" in out[-1].payload.detail
    tc.arm_switch_on = True
    assert loads(tc.submit("SET_LOAD", {"group": "payload", "power_w": 1.8}, S)[1]) == {"payload": 1.8}
    tc_id, _ = tc.submit("HEATER_ENABLE", {"on": True}, S, step="arm")
    assert loads(tc.execute(tc_id, 2 * S)) == {"heater_1": 1.0}
    tc.arm_switch_on = False
    # switching loads off is always allowed (fail-safe)
    assert loads(tc.submit("HEATER_ENABLE", {"on": False}, 3 * S)[1]) == {"heater_1": 0.0}
    assert loads(tc.submit("SET_LOAD", {"group": "payload", "power_w": 0.0}, 3 * S)[1]) == {"payload": 0.0}


def test_ZV_CMD_001_interlock_blind_node_rejects_load_raise():
    sup, tc = make()
    sup.process(Envelope("sim.probe.payload", SourceKind.SIM, 0, S, ThermalReading("payload", float("nan"))))
    assert sup.blind_nodes() == ["payload"] and sup.commanded["payload"] == 0.0
    _, out = tc.submit("SET_LOAD", {"group": "payload", "power_w": 1.0}, 2 * S)
    assert stages(out) == ["REJECTED"] and "no valid temperature source" in out[-1].payload.detail
