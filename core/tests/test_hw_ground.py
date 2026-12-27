"""HIL ground segment and ground-side telecommands."""
import math

import pytest

from zvezda.hw.ground import GroundTcService, HilGround, SupervisorMirror
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    Mode,
    Residual,
    SourceKind,
    TcReport,
    ThermalReading,
)


def hw(payload, t, seq=0, source="hw.probe.fpga"):
    return Envelope(source, SourceKind.HW, seq, t, payload)


def test_twin_gives_primary_residuals_and_ignores_nan():
    g = HilGround()
    out = g.process(hw(ThermalReading("fpga", 31.0), 1_000_000))
    res = [e.payload for e in out if isinstance(e.payload, Residual)]
    assert res[0].channel == "thermal.fpga" and res[0].value == pytest.approx(0.0, abs=1e-6)
    # a probe first heard much later is still initialised from its reading
    late = g.process(hw(ThermalReading("mcu", 40.0), 120_000_000, source="hw.probe.mcu"))
    assert [e.payload.value for e in late if isinstance(e.payload, Residual)] == [pytest.approx(0.0, abs=1e-6)]
    assert g.process(hw(ThermalReading("fpga", math.nan), 121_000_000, seq=1)) == []
    assert all(math.isfinite(v) for v in g.twin.temps_c().values())
    events = []
    for k in range(2, 4):
        events += g.process(hw(ThermalReading("fpga", math.nan), 121_000_000 + k * 1_000_000, seq=k))
    assert "PLAUS_RANGE" in [e.payload.code for e in events if isinstance(e.payload, Event)]


def test_loads_come_from_the_node_and_are_caught_up_from_housekeeping():
    g = HilGround()
    g.process(hw(LoadCommand("payload", 0.7), 1_000_000, source="onboard.supervisor"))
    assert g.twin.loads["payload"] == 0.7
    g.process(hw(Housekeeping({"mode": 4.0, "heater_w": 0.5}), 2_000_000, source="hw.node1"))   # SAFE
    assert g.twin.loads["payload"] == 0.0 and g.twin.loads["bus_5v"] == 2.0 and g.twin.loads["heater_1"] == 0.5   # bus_5v: not switchable


def make_tc():
    sent = []
    mirror = SupervisorMirror(lambda tc_id, payload: sent.append((tc_id, payload)) or True)
    mirror.mode, mirror.link_ok, mirror.arm_switch = Mode.NOMINAL, True, True
    return GroundTcService(mirror), mirror, sent


def stages(envs):
    return [e.payload.stage for e in envs if isinstance(e.payload, TcReport)]


def test_heater_needs_arm_then_execute_and_ack_timeout_fails():
    tc, _, sent = make_tc()
    assert stages(tc.submit("HEATER_ENABLE", {"on": True}, 0)[1]) == ["REJECTED"] and not sent
    tc_id, armed = tc.submit("HEATER_ENABLE", {"on": True}, 0, "arm")
    assert stages(armed) == ["ARMED"]
    _, done = tc.submit("HEATER_ENABLE", {"tc_id": tc_id}, 1_000_000, "execute")
    assert stages(done) == ["ACCEPTED", "STARTED"]
    assert sent == [(tc_id, LoadCommand("heater_1", 1.0))]
    assert stages(tc.tick(7_000_000)) == ["FAILED"] and not tc.pending


def test_interlocks_arm_switch_and_link():
    tc, mirror, sent = make_tc()
    mirror.arm_switch = False
    assert stages(tc.submit("HEATER_ENABLE", {"on": True}, 0, "arm")[1]) == ["REJECTED"]
    assert stages(tc.submit("SET_LOAD", {"group": "payload", "power_w": 0.0}, 0)[1])[-1] == "STARTED"
    mirror.link_ok = False
    assert stages(tc.submit("SET_LOAD", {"group": "payload", "power_w": 0.0}, 0)[1]) == ["REJECTED"]
    assert len(sent) == 1


def test_fault_hooks_only_on_the_emulator():
    tc, mirror, sent = make_tc()
    args = {"fault": "arm_switch", "target": "", "magnitude": 1.0}
    assert stages(tc.submit("FAULT_INJECT", args, 0, "arm")[1]) == ["REJECTED"]     # real hardware
    tc.emulated, mirror.arm_switch = True, False
    assert stages(tc.submit("FAULT_INJECT", args, 0, "arm")[1]) == ["ARMED"] and not sent
    other = {"fault": "sensor_stuck", "target": "mcu", "magnitude": 0.0}
    assert stages(tc.submit("FAULT_INJECT", other, 0, "arm")[1]) == ["REJECTED"]
