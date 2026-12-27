"""TVAC-lite through the real ground TC path on the in-process virtual rig: ARM off and SAFE stop the heater."""
import pytest

from zvezda.sim.plant import REPO_ROOT
from zvezda.tvac import TvacProfile
from zvezda.tvac.bench import VirtualBench
from zvezda.tvac.runner import run_virtual

LEO = REPO_ROOT / "config" / "tvac" / "leo_default.yaml"


def short_profile(**kw):
    p = TvacProfile.from_yaml(LEO)
    return TvacProfile.from_dict({**p.cfg, "compression": 18.0, "orbits": 1, "start_delay_s": 5.0, **kw})


def heater_at(res, t):
    return min(res.heater_applied, key=lambda x: abs(x[0] - t))[1]


def test_bench_submits_through_ground_tc_and_heater_follows():
    b = VirtualBench(seed=2, ground=False)
    b.run_for(3.0)
    assert b.submit("SET_LOAD", {"group": "heater_1", "power_w": 2.0}) == \
        ["ARMED", "ACCEPTED", "STARTED", "ACCEPTED", "COMPLETED"]
    b.run_for(1.0)
    assert b.rig.plant.applied["heater_1"] == 2.0
    b.set_arm(False)
    b.run_for(1.5)
    assert not b.arm_switch and b.submit("SET_LOAD", {"group": "heater_1", "power_w": 2.0})[-1] == "REJECTED"


def test_tvac_on_virtual_rig_eclipse_and_arm_switch_hold():
    p = short_profile()
    res = run_virtual(p, seed=3, ground=False, events={150.0: lambda b: b.set_arm(False)})
    # sun first (4 W), then the ARM switch goes off: heater 0 and the run holds
    assert heater_at(res, 60.0) == pytest.approx(4.0, abs=0.1)
    assert res.state == "HOLD" and heater_at(res, 200.0) == 0.0
    assert res.commands[-1]["power_w"] == 0.0 and "COMPLETED" in res.commands[-1]["stages"]
    full = run_virtual(p, seed=3, ground=False)
    assert full.state == "DONE"
    ecl = p.start_delay_s + p.period_bench_s / 2                  # eclipse centre
    assert heater_at(full, ecl) < 0.2 and heater_at(full, p.start_delay_s + 20) > 3.5
    assert all("COMPLETED" in c["stages"] for c in full.commands)


def test_tvac_aborts_when_the_node_goes_safe():
    p = short_profile()

    def lose_host(b):          # heartbeat stops: the onboard supervisor goes SAFE after 5 s
        b.rig.inject("wifi_dropout", magnitude=8.0)

    res = run_virtual(p, seed=4, ground=False, events={100.0: lose_host})
    assert res.state == "ABORTED" and "SAFE" in res.log[-1][2]
    assert all(w == 0.0 for t, w in res.heater_applied if t > 112.0)
    assert res.commands[-1]["power_w"] == 0.0
