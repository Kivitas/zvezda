"""TVAC-lite: profile shape, scaling and clipping, controller safety holds, the API link."""
import itertools

import numpy as np
import pytest

from zvezda.sim.plant import REPO_ROOT
from zvezda.tvac import NodeStatus, TvacController, TvacProfile
from zvezda.tvac.runner import ApiLink, run_api

LEO = REPO_ROOT / "config" / "tvac" / "leo_default.yaml"


def prof(**kw):
    p = TvacProfile.from_yaml(LEO)
    return TvacProfile.from_dict({**p.cfg, **kw}) if kw else p


def test_eclipse_turns_the_heater_down_and_compression_scales_time():
    p = prof()
    assert p.period_bench_s == pytest.approx(900.0) and p.duration_s == pytest.approx(2700.0)
    t, w = p.samples(5.0)
    ecl = np.array([p.in_eclipse(x) for x in t])
    assert ecl.mean() == pytest.approx(0.35, abs=0.02)
    assert w[~ecl].min() > 3.5 and w[ecl].max() < 0.2           # sun -> ~4 W, eclipse -> Earth IR only
    assert w.max() == pytest.approx(4.0, abs=0.01)              # peak scaling
    # absorbed heat is the OrbitEnvironment's for the spacecraft node
    q = p.spacecraft.environment.external_heat_w(p.spacecraft, 100.0 * 6.0)["panel_pz"]
    assert p.orbit_heat_w(100.0) == pytest.approx(q)
    p2 = prof(compression=3.0)
    assert p2.period_bench_s == pytest.approx(1800.0) and p2.in_eclipse(900.0) and not p2.in_eclipse(100.0)


def test_area_ratio_scaling_clips_to_heater_max():
    p = prof(scaling={"mode": "area_ratio"})
    assert p.raw_heater_w(0.0) > 50.0                             # flux-preserving: ~60 W
    assert p.heater_w(0.0) == 5.0 and p.samples()[1].max() == 5.0
    g = prof(scaling={"mode": "gain", "gain": 0.01, "offset_w": -0.5})
    assert g.heater_w(500.0) == 0.0                               # negative after offset -> clipped at 0
    with pytest.raises(ValueError):
        prof(scaling={"mode": "bogus"})


def run_ctl(ctl, status_at, t_end, dt=1.0):
    out = []
    t = 0.0
    while t <= t_end:
        out += [(t, c.args["power_w"]) for c in ctl.update(t, status_at(t))]
        t += dt
    return out


def test_controller_streams_heater_commands_and_finishes_at_zero():
    p = prof(orbits=1)
    ctl = TvacController(p)
    cmds = run_ctl(ctl, lambda t: NodeStatus(), p.start_delay_s + p.duration_s + 5)
    assert ctl.state == "DONE" and cmds[-1][1] == 0.0
    assert cmds[0][0] == p.start_delay_s and cmds[0][1] == pytest.approx(4.0, abs=0.01)
    ts = np.array([c[0] for c in cmds])
    assert np.all(np.diff(ts) >= p.update_s - 1e-9)
    # one drop into eclipse and one rise out of it
    w = [c[1] for c in cmds[:-1]]           # the last one is the end-of-profile 0 W
    assert sum(1 for a, b in itertools.pairwise(w) if a > 2 and b < 1) == 1
    assert sum(1 for a, b in itertools.pairwise(w) if a < 1 and b > 2) == 1


def test_controller_waits_for_a_healthy_node():
    p = prof()
    ctl = TvacController(p)
    assert ctl.update(40.0, NodeStatus(mode="BOOT")) == [] and ctl.state == "WAIT"
    assert ctl.update(41.0, NodeStatus(arm_switch=False)) == [] and ctl.state == "WAIT"
    assert ctl.update(42.0, NodeStatus())[0].args["power_w"] > 3 and ctl.state == "RUN"
    assert ctl.profile_time(52.0) == pytest.approx(10.0)


def test_arm_off_holds_at_zero_and_safe_aborts():
    p = prof()
    ctl = TvacController(p)
    cmds = run_ctl(ctl, lambda t: NodeStatus(arm_switch=t < 100), 400)
    assert ctl.state == "HOLD" and cmds[-1] == (100.0, 0.0)
    assert all(w == 0.0 for t, w in cmds if t >= 100)
    assert not ctl.resume(401.0, NodeStatus(arm_switch=False))
    assert ctl.resume(402.0, NodeStatus()) and ctl.update(402.0, NodeStatus())[0].args["power_w"] > 0
    ctl2 = TvacController(p)
    cmds2 = run_ctl(ctl2, lambda t: NodeStatus(mode="SAFE" if t >= 200 else "NOMINAL"), 600)
    assert ctl2.state == "ABORTED" and cmds2[-1] == (200.0, 0.0)
    assert ctl2.update(700.0, NodeStatus()) == [] and not ctl2.resume(700.0, NodeStatus())
    ctl3 = TvacController(p)
    run_ctl(ctl3, lambda t: NodeStatus(hk_age_s=10.0 if t > 300 else 0.5), 320)
    assert ctl3.state == "HOLD" and ctl3.log[-1][2] == "housekeeping stale"


def test_api_link_arms_then_executes_and_zeroes_on_exit():
    posts, health = [], {"mode": "NOMINAL", "arm_switch": True, "running": True}

    def post(path, body):
        posts.append(body)
        if body["step"] == "arm":
            return {"tc_id": len(posts), "stage": "ARMED", "reports": [{"stage": "ARMED"}]}
        return {"tc_id": body["args"]["tc_id"], "stage": "STARTED",
                "reports": [{"stage": "ACCEPTED"}, {"stage": "STARTED"}]}

    clock = {"t": 0.0}

    def sleep(dt):
        clock["t"] += dt
        if clock["t"] > 300:
            health["mode"] = "SAFE"

    res = run_api(prof(), ApiLink(get=lambda path: dict(health), post=post), clock=lambda: clock["t"],
                  sleep=sleep, poll_s=5.0)
    assert res.state == "ABORTED" and res.commands[0]["stages"] == ["ARMED", "ACCEPTED", "STARTED"]
    assert posts[0] == {"command": "SET_LOAD", "args": {"group": "heater_1", "power_w": 4.0}, "step": "arm"}
    assert posts[1]["args"] == {"tc_id": 1} and posts[1]["step"] == "execute"
    assert res.commands[-1]["power_w"] == 0.0


def test_clis_dry_run_and_design(tmp_path, capsys):
    from zvezda.calib.__main__ import main as calib_main
    from zvezda.tvac.__main__ import main as tvac_main

    assert tvac_main(["--profile", str(LEO), "--dry-run"]) == 0
    assert "eclipse" in capsys.readouterr().out
    out = tmp_path / "exc.yaml"
    assert calib_main(["design", "--out", str(out)]) == 0
    from zvezda.calib import ExcitationProfile

    prof = ExcitationProfile.read(out)
    assert prof.telecommands and prof.telecommands[-1].t_s < prof.duration_s
