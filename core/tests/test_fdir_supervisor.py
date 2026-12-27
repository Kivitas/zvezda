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


def test_ZV_FDIR_001_red_limit_cuts_heater_within_1s_host_disconnected():
    sup = Supervisor.from_config()
    sup.process(env(0, LoadCommand("heater_1", 1.0)))
    breach = 10 * DT
    for i in range(1, 30):
        t = i * DT
        out = sup.process(temp(t, "battery", 46.0 if t >= breach else 30.0))
        if "heater_1" in loads(out):
            break
    assert loads(out)["heater_1"] == 0.0 and loads(out)["payload"] == 0.0
    assert t - breach < 1_000_000
    assert sup.mode is Mode.SAFE
    assert {"FDIR_LIMIT_RED", "FDIR_LOAD_SHED"} <= set(codes(out))


def test_ZV_FDIR_013_debounce_and_yellow():
    sup = booted()
    out = sup.process(temp(DT, "battery", 36.0))
    assert codes(out) == ["FDIR_LIMIT_YELLOW"] and out[0].payload.level == "L1"
    assert set(out[0].payload.data) == {"channel", "value", "limit", "action"}
    for i, c in enumerate([46, 46, 30, 46, 46], start=2):
        sup.process(temp(i * DT, "battery", c))
    assert sup.mode is Mode.NOMINAL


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


def test_ZV_FDIR_019_l0_event_isolates_and_protection_stays_on():
    sup = booted()
    ev = Event("PLAUS_STUCK", Severity.MEDIUM, "thermal", "thermal.battery", "stuck", "L0")
    out = sup.process(env(DT, ev, "ground.anomaly"))
    assert codes(out) == ["FDIR_ISOLATE"] and sup.mode is Mode.DEGRADED
    assert sup.process(env(2 * DT, ev, "ground.anomaly")) == []
    for i in range(3, 6):
        sup.process(temp(i * DT, "battery", 50.0))
    assert sup.mode is Mode.SAFE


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
