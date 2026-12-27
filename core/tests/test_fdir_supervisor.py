"""FDIR: mode machine and onboard supervisor."""
import pytest

from zvezda.fdir import LEGAL_TRANSITIONS, IllegalTransition, ModeMachine, Supervisor
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    Mode,
    ModeChange,
    PowerReading,
    Severity,
    SourceKind,
    ThermalReading,
)

DT = 100_000


def env(t, payload, source="sim"):
    return Envelope(source, SourceKind.SIM, 0, t, payload)


def hb(t):
    return env(t, Housekeeping({"ground_heartbeat": 1}), "ground")


def temp(t, node, c):
    return env(t, ThermalReading(node, c))


def power(t, group, w):
    return env(t, PowerReading(group, 5.0, w / 5.0, w))


def booted(**kw):
    sup = Supervisor.from_config(**kw)
    sup.process(hb(0))
    return sup


def loads(out):
    return {e.payload.group: e.payload.power_w for e in out if isinstance(e.payload, LoadCommand)}


def codes(out):
    return [e.payload.code for e in out if isinstance(e.payload, Event)]


def test_ZV_FDIR_010_legal_and_illegal_transitions():
    for src in Mode:
        for dst in Mode:
            m = ModeMachine()
            m.mode = src
            if dst in LEGAL_TRANSITIONS[src]:
                assert m.transition(dst, "x", 0, by_ground=True).payload == ModeChange(src, dst, "x")
                assert m.mode is dst
            else:
                with pytest.raises(IllegalTransition):
                    m.transition(dst, "x", 0, by_ground=True)
                assert m.mode is src


@pytest.mark.parametrize("src", [Mode.DEGRADED, Mode.SAFE, Mode.SURVIVAL])
def test_ZV_FDIR_011_nominal_only_by_ground_and_without_breach(src):
    m = ModeMachine()
    m.mode = src
    with pytest.raises(IllegalTransition):
        m.transition(Mode.NOMINAL, "auto", 0)
    with pytest.raises(IllegalTransition):
        m.transition(Mode.NOMINAL, "tc", 0, by_ground=True, breach_active=True)
    m.transition(Mode.NOMINAL, "tc", 0, by_ground=True)


def test_ZV_FDIR_012_self_test_outcomes():
    assert booted().mode is Mode.NOMINAL
    sup = Supervisor.from_config(self_test_ok=False)
    out = sup.process(hb(0))
    assert sup.mode is Mode.SURVIVAL
    assert loads(out) == {"bus_5v": 0.0, "heater_1": 0.0, "payload": 0.0}


S = 1_000_000
PROBE = "sim.probe.battery"


@pytest.mark.parametrize("breach_s", [10.001, 10.5, 10.999])
def test_ZV_FDIR_001_red_limit_cuts_heater_within_1s_at_1hz_host_disconnected(breach_s):
    """Real probe rate (1 Hz), no ground segment, host heartbeat stopped at 8 s."""
    sup = Supervisor.from_config()
    sup.process(hb(0))
    ok, _ = sup.command_load("heater_1", 1.0, 0, authorised=True)   # TC-approved heater on
    assert ok
    breach = round(breach_s * S)
    cut = None
    for i in range(1, 13):
        t = i * S
        if t <= 8 * S:
            sup.process(hb(t))
        # truth crosses red (45 C) at `breach`; the probe sees it at its next 1 Hz sample
        out = sup.process(env(t, ThermalReading("battery", 45.5 if t >= breach else 44.5), PROBE))
        if loads(out).get("heater_1") == 0.0:
            cut = t
            break
    assert cut is not None and cut - breach < S
    assert "FDIR_LIMIT_RED" in codes(out) and "FDIR_HOST_LOST" not in codes(out)
    assert loads(out)["payload"] == 0.0 and sup.mode is Mode.SAFE


def test_ZV_FDIR_001_persistence_is_time_based():
    """At 10 Hz a breach must persist persist_s (0.5 s = 5 samples); at 1 Hz one sample trips."""
    sup = booted()
    sup.process(env(0, ThermalReading("battery", 44.8), PROBE))
    for i in range(1, 5):
        out = sup.process(env(i * DT, ThermalReading("battery", 45.2), PROBE))
        assert "FDIR_LIMIT_RED" not in codes(out)
    out = sup.process(env(5 * DT, ThermalReading("battery", 45.2), PROBE))
    assert "FDIR_LIMIT_RED" in codes(out) and sup.mode is Mode.SAFE
    sup = booted()
    sup.process(env(0, ThermalReading("battery", 44.8), PROBE))
    sup.process(env(S, ThermalReading("battery", 45.1), PROBE))
    assert sup.mode is Mode.SAFE


def test_ZV_FDIR_013_debounce_and_yellow():
    sup = booted()
    out = sup.process(temp(DT, "battery", 36.0))
    assert codes(out) == ["FDIR_LIMIT_YELLOW"] and out[0].payload.level == "L1"
    assert set(out[0].payload.data) == {"channel", "value", "limit", "action"}
    sup = booted()
    sup.process(temp(DT, "battery", 44.8))
    for i, c in enumerate([45.2, 45.2, 44.9, 45.2, 45.2, 44.9], start=2):
        sup.process(temp(i * DT, "battery", c))
    assert sup.mode is Mode.NOMINAL


def test_ZV_FDIR_023_alternating_sources_do_not_reset_each_other():
    """Probe (1 Hz) reads hot, IR (0.5 Hz) reads cool: the hot source still trips (fail-safe)."""
    sup = booted()
    out = []
    for i in range(1, 6):
        t = i * S
        sup.process(hb(t))
        out += sup.process(env(t, ThermalReading("battery", 46.0 if i >= 3 else 40.0), PROBE))
        if i % 2 == 0:
            out += sup.process(env(t + 1, ThermalReading("battery", 40.0), "sim.ir_array"))
        if i == 3:
            assert sup.mode is Mode.SAFE   # first hot probe sample
    assert "FDIR_LIMIT_RED" in codes(out) and sup.hot_nodes() == ["battery"]
    # 10 Hz interleaved sources: hot source persists 0.5 s on its own count
    sup = booted()
    for i in range(12):
        sup.process(env(i * DT, ThermalReading("payload", 60.2 if i else 59.8), "a"))
        sup.process(env(i * DT + 1, ThermalReading("payload", 50.0), "b"))
        if i < 4:
            assert sup.mode is Mode.NOMINAL
    assert sup.mode is Mode.SAFE


def test_ZV_FDIR_002_host_loss_over_5s_goes_safe():
    sup = booted()
    assert sup.process(temp(5_000_000, "mcu", 20.0)) == []
    out = sup.process(temp(5_000_000 + DT, "mcu", 20.0))
    assert sup.mode is Mode.SAFE and "FDIR_HOST_LOST" in codes(out)
    assert loads(out) == {"bus_5v": 1.0, "heater_1": 0.0, "payload": 0.0}


def test_ZV_FDIR_002_heartbeat_keeps_nominal_and_never_connected_host_is_lost():
    sup = booted()
    for i in range(1, 20):
        sup.process(hb(i * 1_000_000))
    assert sup.mode is Mode.NOMINAL
    sup.reset()
    sup.process(temp(0, "mcu", 20.0))
    sup.tick(6_000_000)
    assert sup.mode is Mode.SAFE


def test_ZV_FDIR_014_overcurrent_sheds_group_and_goes_safe():
    sup = booted()
    sup.process(env(0, LoadCommand("payload", 1.5)))
    assert sup.process(power(DT, "bus_5v", 3.5)) == []
    out = sup.process(power(DT + 2_000_000, "bus_5v", 3.5))
    assert "FDIR_OVERCURRENT" in codes(out) and loads(out)["bus_5v"] == 0.0
    assert sup.mode is Mode.SAFE
    ok, blocked = sup.command_load("bus_5v", 0.5, 3_000_000)
    assert not ok and codes(blocked) == ["FDIR_CMD_BLOCKED"]


def test_ZV_FDIR_015_short_power_transient_ignored_and_protected_bus_not_switched_off():
    sup = booted()
    for i, w in enumerate([3.5, 2.0, 3.5]):
        sup.process(power(i * 1_500_000, "bus_5v", w))
        sup.process(hb(i * 1_500_000))
    assert sup.mode is Mode.NOMINAL
    sup.process(power(3_100_000, "bus_3v3", 3.0))
    out = sup.process(power(5_100_000, "bus_3v3", 3.0))
    assert sup.mode is Mode.SAFE and loads(out).get("bus_3v3") != 0.0


def test_ZV_FDIR_016_blocked_and_clamped_commands_in_safe():
    sup = booted()
    sup.tick(6_000_000)
    out = sup.process(env(6_100_000, LoadCommand("payload", 1.5), "ground"))
    assert codes(out) == ["FDIR_CMD_BLOCKED"] and loads(out) == {}
    out = sup.process(env(6_200_000, LoadCommand("bus_5v", 2.0), "ground"))
    assert loads(out) == {"bus_5v": 1.0}
    out = sup.process(env(6_300_000, LoadCommand("bus_3v3", 0.8), "ground"))
    assert loads(out) == {"bus_3v3": 0.8} and codes(out) == []


def test_ZV_FDIR_017_recover_refused_while_breach_active():
    sup = booted()
    for i in range(1, 4):
        sup.process(temp(i * DT, "payload", 65.0))
    why, _ = sup.recover(4 * DT)
    assert "thermal.payload" in why and sup.mode is Mode.SAFE
    sup.process(temp(5 * DT, "payload", 40.0))
    why, _ = sup.recover(6 * DT)
    assert why == "" and sup.mode is Mode.NOMINAL
    assert sup.commanded["payload"] == 0.0  # loads are not silently restored


def test_ZV_FDIR_018_critical_battery_goes_survival_via_safe():
    sup = booted()
    out = []
    for i in range(1, 4):
        out += sup.process(temp(i * DT, "battery", 56.0))
    modes = [e.payload.to_mode for e in out if isinstance(e.payload, ModeChange)]
    assert modes == [Mode.SAFE, Mode.SURVIVAL]
    assert sup.commanded["bus_5v"] == 0.0 and sup.commanded["bus_3v3"] == 0.8


HEAT_C_PER_WS = 0.03   # battery heating, C/s per W (~7x the real 1/220 J/K, for test speed)
STUCK_S = Supervisor.from_config().rules["plausibility"]["stuck_s"]


def _heated_battery(sup, probe_stuck_at_s, ir=False, until_s=None):
    """Closed loop: the battery truth heats while heater_1 is commanded on; the probe freezes."""
    until_s = until_s or int(probe_stuck_at_s + STUCK_S + 60)
    truth = 30.0
    frozen = None
    out = []
    for i in range(1, until_s + 1):
        t = i * S
        sup.process(hb(t))
        truth += HEAT_C_PER_WS * sup.commanded["heater_1"]
        if i >= probe_stuck_at_s and frozen is None:
            frozen = round(truth / 0.0625) * 0.0625
        noise = 0.0625 * (i % 3 - 1)                    # quantised probe noise
        reading = frozen if frozen is not None else round(truth / 0.0625) * 0.0625 + noise
        out += sup.process(env(t, ThermalReading("battery", reading), PROBE))
        if ir and i % 2 == 0:
            out += sup.process(env(t + 1, ThermalReading("battery", truth + 0.1 * (i % 3 - 1)), "sim.ir_array"))
    return truth, out


def test_ZV_FDIR_019_stuck_probe_on_heated_battery_goes_safe_without_ground():
    sup = booted()
    assert sup.command_load("heater_1", 1.0, 0, authorised=True)[0]
    truth, out = _heated_battery(sup, probe_stuck_at_s=10)
    iso = [e for e in out if isinstance(e.payload, Event) and e.payload.code == "FDIR_ISOLATE"]
    assert iso and iso[0].payload.data["action"] == "safe"
    assert iso[0].t_aligned_us <= (10 + STUCK_S + 1) * S    # stuck_s at 1 Hz
    assert sup.mode is Mode.SAFE and sup.commanded["heater_1"] == 0.0
    assert "thermal.battery" in sup.isolated and sup.blind_nodes() == ["battery"]
    assert truth < 45.0                                    # heater went off before the real node overheated
    ok, blocked = sup.command_load("heater_1", 1.0, 200 * S, authorised=True)
    assert not ok and codes(blocked) == ["FDIR_CMD_BLOCKED"]


def test_ZV_FDIR_019_stuck_probe_with_valid_ir_keeps_protection():
    """With a second valid source the node is not blind: the IR array still trips red."""
    sup = booted()
    assert sup.command_load("heater_1", 1.0, 0, authorised=True)[0]
    truth, out = _heated_battery(sup, probe_stuck_at_s=10, ir=True, until_s=int(STUCK_S + 300))
    assert "thermal.battery@sim.probe.battery" in sup.isolated and sup.blind_nodes() == []
    red = [e for e in out if isinstance(e.payload, Event) and e.payload.code == "FDIR_LIMIT_RED"]
    assert red and sup.mode is Mode.SAFE and sup.commanded["heater_1"] == 0.0
    assert truth < 45.0 + HEAT_C_PER_WS * 2.5              # cut within one IR period of the breach


def test_ZV_FDIR_019_blind_non_critical_node_sheds_its_loads_and_blocks_raises():
    sup = booted()
    out = sup.process(env(DT, ThermalReading("payload", float("nan")), "sim.probe.payload"))
    assert codes(out)[0] == "FDIR_ISOLATE" and out[0].payload.data["action"] == "shed"
    assert loads(out) == {"payload": 0.0} and sup.mode is Mode.DEGRADED
    out = sup.process(env(2 * DT, LoadCommand("payload", 1.0), "ground"))
    assert codes(out) == ["FDIR_CMD_BLOCKED"] and loads(out) == {}
    ok, out = sup.command_load("payload", 1.0, 3 * DT, authorised=True)
    assert not ok and "no valid temperature source" in out[0].payload.message
    assert sup.command_load("payload", 0.0, 4 * DT)[0]      # reductions always allowed
    out = sup.process(env(5 * DT, ThermalReading("payload", float("nan")), "sim.probe.payload"))
    assert codes(out) == []                                 # latched, no repeat


def test_ZV_FDIR_019_nan_battery_goes_safe():
    sup = booted()
    out = sup.process(env(DT, ThermalReading("battery", float("nan")), PROBE))
    assert "FDIR_ISOLATE" in codes(out) and sup.mode is Mode.SAFE and loads(out)["heater_1"] == 0.0


def test_ZV_FDIR_024_onboard_range_and_rate_checks():
    sup = booted()
    sup.process(env(0, ThermalReading("payload", 30.0), "a"))
    sup.process(env(0, ThermalReading("payload", 30.0), "b"))
    out = sup.process(env(S, ThermalReading("payload", 300.0), "a"))       # out of range, not a breach
    assert codes(out) == ["FDIR_ISOLATE"] and sup.mode is Mode.DEGRADED
    out = sup.process(env(S, ThermalReading("payload", 50.0), "b"))         # 20 C/s jump
    assert codes(out)[0] == "FDIR_ISOLATE" and sup.blind_nodes() == ["payload"]
    assert sup.hot_nodes() == []


def test_ZV_FDIR_025_external_l0_is_advisory_and_protection_stays_on():
    sup = booted()
    ev = Event("PLAUS_STUCK", Severity.MEDIUM, "thermal", "thermal.payload", "stuck", "L0")
    out = sup.process(env(DT, ev, "ground.anomaly"))
    assert codes(out)[0] == "FDIR_ISOLATE" and sup.mode is Mode.DEGRADED and loads(out) == {"payload": 0.0}
    assert sup.process(env(2 * DT, ev, "ground.anomaly")) == []
    sup.process(env(3 * DT, ThermalReading("payload", 61.0), "sim.probe.payload"))
    assert sup.mode is Mode.SAFE           # ground advisory never removes onboard protection
    sup = booted()
    sup.rules["isolation"]["accept_external_l0"] = False
    assert sup.process(env(DT, ev, "ground.anomaly")) == [] and sup.mode is Mode.NOMINAL
    ev = Event("PLAUS_RATE", Severity.MEDIUM, "thermal", "thermal.battery", "rate", "L0", {"source_id": PROBE})
    sup = booted()
    sup.process(env(0, ThermalReading("battery", 30.0), "sim.ir_array"))
    sup.process(env(DT, ev, "ground.anomaly"))
    assert f"thermal.battery@{PROBE}" in sup.isolated and sup.mode is Mode.DEGRADED


def test_ZV_FDIR_026_raw_load_commands_cannot_bypass_tc_interlocks():
    sup = booted()
    for group, w in (("heater_1", 1000.0), ("heater_1", 1.0), ("payload", 3.0), ("bus_5v", 11.0)):
        out = sup.process(env(DT, LoadCommand(group, w), "api"))
        assert codes(out) == ["FDIR_CMD_BLOCKED"] and loads(out) == {}, (group, w)
        assert out[0].payload.data["action"] == "blocked"
    assert sup.commanded["heater_1"] == 0.0
    assert loads(sup.process(env(DT, LoadCommand("payload", 2.0), "api"))) == {"payload": 2.0}
    assert sup.command_load("heater_1", 1.0, 2 * DT, authorised=True)[0]
    assert sup.command_load("payload", 3.0, 2 * DT, authorised=True)[0]
    sup = booted()
    sup.process(env(0, ThermalReading("payload", 59.0), "p"))
    sup.process(env(DT, LoadCommand("payload", 0.5), "api"))
    sup.process(env(S, ThermalReading("payload", 60.5), "p"))
    assert sup.mode is Mode.SAFE
    ok, out = sup.command_load("payload", 1.0, 2 * S, authorised=True)
    assert not ok and codes(out) == ["FDIR_CMD_BLOCKED"]


def test_ZV_FDIR_002_heartbeat_key_presence_counts():
    sup = booted()
    for i in range(1, 20):
        sup.process(env(i * S, Housekeeping({"ground_heartbeat": 0}), "ground"))
    assert sup.mode is Mode.NOMINAL


def test_ZV_FDIR_020_deterministic_with_contiguous_seq():
    def run():
        sup = Supervisor.from_config(kind=SourceKind.HW)
        out = []
        for i in range(80):
            out += sup.process(temp(i * DT, "battery", 30.0 + i * 0.4))
        return out

    a, b = run(), run()
    assert a == b and a
    assert [e.seq for e in a] == list(range(len(a)))
    assert all(e.kind is SourceKind.HW for e in a)


def test_ZV_FDIR_022_breach_during_boot_enters_safe_after_self_test():
    sup = Supervisor.from_config()
    sup.rules["self_test"]["auto"] = False
    for i in range(3):
        sup.process(temp(i * DT, "battery", 50.0))
    assert sup.mode is Mode.BOOT
    sup.run_self_test(True, 3 * DT)
    assert sup.mode is Mode.SAFE


def test_ZV_FDIR_022_critical_during_boot_goes_survival_without_auto_self_test():
    sup = Supervisor.from_config()
    sup.rules["self_test"]["auto"] = False
    out = []
    for i in range(3):
        out += sup.process(temp(i * DT, "battery", 56.0))
    assert sup.mode is Mode.SURVIVAL
    assert loads(out)["heater_1"] == 0.0 and loads(out)["bus_5v"] == 0.0
    assert sup.run_self_test(True, 3 * DT) == [] and sup.mode is Mode.SURVIVAL


# ----------------------------------------------------------------- Stage 2 review regressions
def _lab(**kw):
    from zvezda.fdir.config import DEFAULT_SPACECRAFT
    return Supervisor.from_config(DEFAULT_SPACECRAFT.parent / "lab_rig.yaml", **kw)


def test_power_up_commands_boot_caps_heaters_off():
    """Loads power up at the BOOT caps: heater_1 and payload are commanded off before the self-test."""
    sup = Supervisor.from_config()
    assert sup.commanded["heater_1"] == 0.0 and sup.commanded["payload"] == 0.0
    out = sup.tick(0)
    kinds = [type(e.payload).__name__ for e in out]
    assert kinds == ["LoadCommand", "LoadCommand", "ModeChange"]
    assert loads(out) == {"heater_1": 0.0, "payload": 0.0} and codes(out) == []
    assert sup.mode is Mode.NOMINAL
    # without the automatic self-test the BOOT caps hold until it is run
    sup = Supervisor.from_config()
    sup.rules["self_test"]["auto"] = False
    sup.tick(0)
    assert sup.mode is Mode.BOOT
    assert not sup.command_load("payload", 1.5, 0, authorised=True)[0]
    assert not sup.command_load("heater_1", 1.0, 0, authorised=True)[0]
    assert sup.commanded["payload"] == 0.0 and sup.commanded["heater_1"] == 0.0
    sup.run_self_test(True, 1)
    assert sup.command_load("payload", 1.5, 2, authorised=True)[0]


def test_ZV_FDIR_024_out_of_range_sample_is_not_the_rate_reference():
    """A range-failed sample must not make the first good sample after MODE_RECOVER a 'jump'
    (which re-isolated the probe and sent a safe node to SAFE a second time)."""
    sup = booted()
    sup.process(env(S, ThermalReading("battery", 25.0), PROBE))
    sup.process(hb(2 * S))
    sup.process(env(2 * S, ThermalReading("battery", 200.0), PROBE))
    assert sup.mode is Mode.SAFE and sup.blind_nodes() == ["battery"]
    sup.process(hb(3 * S))
    assert sup.recover(3 * S)[0] == ""
    out = sup.process(env(4 * S, ThermalReading("battery", 25.0625), PROBE))
    assert out == [] and sup.mode is Mode.NOMINAL and sup.blind_nodes() == []
    assert sup.hot_nodes() == []


def test_ZV_FDIR_019_stuck_run_ignores_out_of_range_samples():
    """Range-failed samples neither count towards nor reset a stuck run."""
    sup = booted()
    iso_t = None
    for i in range(int(STUCK_S) + 5):
        t = i * S
        sup.process(hb(t))
        sup.process(env(t, ThermalReading("payload", 30.0 + 0.0625 * (i % 2)), "b"))   # healthy
        v = 200.0 if i == 100 else 25.0
        out = sup.process(env(t, ThermalReading("payload", v), "a"))
        if i == 100:
            assert "PLAUS_RANGE" in out[0].payload.message
            assert sup.recover(t)[0] == ""
        elif any("PLAUS_STUCK" in e.payload.message for e in out if isinstance(e.payload, Event)):
            iso_t = iso_t or t
    assert iso_t == STUCK_S * S


def test_quiet_ds18b20_is_not_stuck():
    """A healthy probe on a quiet bench repeating one LSB value for 2 min is not isolated."""
    sup = booted()
    for i in range(900):
        sup.process(hb(i * S))
        out = sup.process(env(i * S, ThermalReading("panel_pz", 22.0 + (0.0625 if i % 120 == 0 else 0.0)),
                              "hw.probe.panel_pz"))
        assert codes(out) == [], i
    assert sup.mode is Mode.NOMINAL


def test_lab_rig_unswitchable_bus_5v_no_false_overcurrent_in_safe():
    """Lab rig: bus_5v has no switch (2.06 W dummy loads). SAFE leaves it at nominal, so the
    measured 2.06 W raises no FDIR_OVERCURRENT; a real 5 V overcurrent still goes SAFE, unshed."""
    sup = _lab()
    assert sup.limits.fixed_groups == {"bus_5v"}
    sup.process(hb(0))
    sup.tick(6 * S)
    assert sup.mode is Mode.SAFE and sup.commanded["bus_5v"] == 2.0
    for i in range(10):
        assert codes(sup.process(power((6 + i) * S, "bus_5v", 2.06))) == []
    assert sup.faulted_groups == set()
    sup = _lab()
    sup.process(hb(0))
    out = []
    for i in range(3):
        out += sup.process(power(i * S, "bus_5v", 3.0))
        sup.process(hb(i * S))
    ev = [e.payload for e in out if isinstance(e.payload, Event) and e.payload.code == "FDIR_OVERCURRENT"]
    assert ev and ev[0].data["action"] == "safe" and sup.mode is Mode.SAFE
    assert "bus_5v" not in sup.faulted_groups and sup.commanded["bus_5v"] == 2.0
    # spacecraft config (switchable bus_5v) keeps the 1.0 W SAFE cap
    assert Supervisor.from_config().limits.fixed_groups == frozenset()
