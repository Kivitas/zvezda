import numpy as np
import pytest
from test_anomaly_helpers import DT_US, ar1, merge, power_env, residual_envs, thermal_env

from zvezda.anomaly import AnomalyStage, IncidentCorrelator, ResidualChannelConfig, cusum_arl1, design_cusum
from zvezda.messages import Envelope, Event, Residual, SourceKind

REQUIRED = {"stat", "threshold", "direction", "first_t_us"}


def run(stage, envs):
    out = []
    for e in envs:
        out += stage.process(e)
    return out


def events(out, code=None):
    evs = [e.payload for e in out]
    return [ev for ev in evs if code is None or ev.code == code]


def test_event_envelope_contract():
    st = AnomalyStage(residual_config={"*": {"warmup": 60}})
    x = np.random.default_rng(0).normal(0, 1, 1200)
    x[900:] += 3.0
    out = run(st, residual_envs("thermal.regulator", x))
    assert out
    for env in out:
        assert env.source_id == "ground.anomaly" and env.kind == SourceKind.GROUND
        ev = env.payload
        assert isinstance(ev, Event) and ev.level == "L3" and ev.subsystem == "thermal"
        assert REQUIRED <= set(ev.data) and ev.data["direction"] in "+-"
        assert ev.channel == "thermal.regulator"
        Envelope.from_dict(env.to_dict())  # round-trips
    assert [e.seq for e in out] == list(range(1, len(out) + 1))


def _step_delays(shift_sigma, n_seeds=12):
    """White 10 Hz noise; step expressed in units of the 1 s-mean sigma."""
    delays = []
    onset_err = []
    for seed in range(n_seeds):
        rng = np.random.default_rng(100 + seed)
        warm, post = 1800, 300
        x = rng.normal(0, 1.0, (warm + post) * 10)
        t0 = (warm + 50) * 10
        x[t0:] += shift_sigma / np.sqrt(10)
        st = AnomalyStage()
        out = run(st, residual_envs("power.bus_5v", x))
        cus = [e for e in out if e.payload.code == "ANOM_CUSUM" and e.payload.data["direction"] == "+"
               and e.t_aligned_us >= t0 * DT_US]
        if cus:
            delays.append((cus[0].t_aligned_us - t0 * DT_US) / 1e6)
            onset_err.append((cus[0].payload.data["first_t_us"] - t0 * DT_US) / 1e6)
    return np.array(delays), np.array(onset_err)


def test_detects_1sigma_step_within_expected_delay():
    k, h = design_cusum(1e6, 1.0)
    expected = cusum_arl1(k, h, 1.0)  # ~25.6 s at 1 Hz
    d, onset_err = _step_delays(1.0)
    assert len(d) == 12
    assert 0.5 * expected < np.median(d) < 1.6 * expected + 1.0
    assert np.median(np.abs(onset_err)) < 15.0  # onset estimate near the true step


def test_debounce_one_alarm_per_direction():
    st = AnomalyStage(residual_config={"*": {"warmup": 60, "ewma_enabled": False}})
    x = np.random.default_rng(5).normal(0, 1, 3000)
    x[1000:] += 2.0
    out = run(st, residual_envs("thermal.mcu", x))
    plus = [e for e in events(out, "ANOM_CUSUM") if e.data["direction"] == "+"]
    assert len(plus) == 1


def test_drift_detected_by_ewma_or_cusum():
    rng = np.random.default_rng(7)
    n = 2400 * 10
    x = 0.5 * ar1(rng, n, 0.9)
    t0 = 1900 * 10
    x[t0:] += np.arange(n - t0) * (0.4 / 600)  # slow ramp: +0.4 per 60 s
    out = run(AnomalyStage(), residual_envs("thermal.battery", x))
    evs = [e for e in out if e.payload.code in ("ANOM_EWMA", "ANOM_CUSUM")]
    assert evs, "drift not detected"
    first = evs[0]
    assert first.payload.data["direction"] == "+"
    assert first.t_aligned_us > t0 * DT_US
    assert first.payload.data["first_t_us"] <= first.t_aligned_us


def test_no_alarm_on_clean_ar1_channels():
    rng = np.random.default_rng(8)
    st = AnomalyStage()
    streams = [residual_envs(f"thermal.n{i}", ar1(rng, 3600 * 10, 0.97, 0.2)) for i in range(4)]
    out = run(st, merge(*streams))
    assert not out


def test_input_modes_and_channel_override():
    st = AnomalyStage(residual_config={"thermal.radio": {"enabled": False},
                                       "power": ResidualChannelConfig(warmup=30, cusum_arl0_s=1e4)})
    assert st.config_for("power.bus_3v3").warmup == 30
    assert st.config_for("thermal.fpga").warmup == 1800
    x = np.random.default_rng(9).normal(0, 1, 3000)
    x[2000:] += 5
    assert run(st, residual_envs("thermal.radio", x)) == []
    with pytest.raises(ValueError):
        ResidualChannelConfig(input="bogus")
    with pytest.raises(ValueError):
        AnomalyStage(residual_config={"*": {"warmup_s": 3}})
    fam = AnomalyStage().expected_false_alarms_per_hour([f"thermal.n{i}" for i in range(15)])
    assert fam == pytest.approx(0.108, rel=1e-6)


def _readings_with_faults():
    rng = np.random.default_rng(3)
    envs = []
    for i in range(3000):  # 300 s
        t = i * DT_US
        temp = 30.0 + 0.05 * rng.normal()
        if 1000 <= i < 2600:
            temp = 31.0  # stuck from 100 s
        if i == 2800:
            temp = 200.0  # out of range and rate spike
        if i in (500, 501, 502):
            continue  # three lost packets
        envs.append(thermal_env("regulator", temp, i + 1, t, source_id="sim.probe.regulator"))
        envs.append(power_env("bus_5v", 2.0 + 0.01 * rng.normal(), i + 1, t))
    return envs


def test_plausibility_checks():
    out = run(AnomalyStage(), _readings_with_faults())
    codes = [e.payload.code for e in out]
    assert all(e.payload.level == "L0" for e in out)
    gap = [e.payload for e in out if e.payload.code == "PLAUS_SEQ_GAP"]
    assert [(g.channel, g.subsystem, g.data["stat"]) for g in gap] == [
        ("sim.probe.regulator", "thermal", 3.0), ("sim.power", "power", 3.0)]
    stuck = [e for e in out if e.payload.code == "PLAUS_STUCK"]
    assert len(stuck) == 1
    assert stuck[0].payload.channel == "thermal.regulator"
    assert stuck[0].t_aligned_us == pytest.approx(1000 * DT_US + 120e6, abs=2 * DT_US)
    assert stuck[0].payload.data["first_t_us"] == pytest.approx(1000 * DT_US, abs=2 * DT_US)
    rng_ev = [e.payload for e in out if e.payload.code == "PLAUS_RANGE"]
    assert len(rng_ev) == 1 and rng_ev[0].data["direction"] == "+" and rng_ev[0].data["threshold"] == 125.0
    rate = [e.payload for e in out if e.payload.code == "PLAUS_RATE"]
    assert len(rate) >= 1 and rate[0].data["direction"] == "+"
    assert "power.bus_5v" not in {e.payload.channel for e in out}
    for e in out:
        assert REQUIRED <= set(e.payload.data)
        assert e.payload.data["source_id"] in ("sim.probe.regulator", "sim.power")
    assert codes.count("PLAUS_RANGE") == 1


def test_secondary_source_has_its_own_plausibility_channel():
    """A second source on a node (IR array) is checked on ``thermal.<node>@<short_source>``."""
    envs = []
    for i in range(1500):
        t = i * DT_US
        envs.append(thermal_env("battery", 20.0 + 0.05 * np.sin(i), i + 1, t, source_id="sim.probe.battery"))
        envs.append(thermal_env("battery", 31.0, i + 1, t, source_id="sim.ir_array"))   # stuck IR
    out = run(AnomalyStage(seq_gap=False), envs)
    stuck = [e.payload for e in out if e.payload.code == "PLAUS_STUCK"]
    assert [(p.channel, p.data["source_id"]) for p in stuck] == [("thermal.battery@ir_array", "sim.ir_array")]


def test_flush_pushes_last_bin_and_gap_restarts_whitener():
    cfg = {"*": {"warmup": 30, "ewma_enabled": False, "cusum_arl0_s": 1e4}}
    st = AnomalyStage(residual_config=cfg)
    x = np.random.default_rng(5).normal(0, 1, 600)   # 60 s of 10 Hz -> 30 s warm-up + 30 s
    x[-10:] = 400.0                                   # the last 1 s bin is the only anomalous one
    out = run(st, residual_envs("power.bus_5v", x))
    assert out == []
    fl = st.flush()
    assert [e.payload.code for e in fl] == ["ANOM_CUSUM"]
    assert fl[0].t_aligned_us == 59 * 1_000_000 and st.flush() == []
    # gap: the whitener differences against nothing, not against the pre-gap sample
    ch = st._res["power.bus_5v"]
    assert ch.whitener._prev is not None
    st.process(residual_envs("power.bus_5v", np.zeros(1), t0_us=200_000_000)[0])
    st.flush()
    assert ch.whitener._prev == 0.0


def test_determinism_and_reset():
    rng = np.random.default_rng(11)
    x = rng.normal(0, 1, 6000)
    x[4000:] += 2.0
    stream = merge(residual_envs("thermal.regulator", x), residual_envs("power.bus_5v", x[::-1].copy()),
                   _readings_with_faults())

    def full(stage, corr):
        out = []
        for e in stream:
            evs = stage.process(e)
            out += evs
            for ev in [e, *evs]:
                out += corr.process(ev)
        return [o.to_dict() for o in out]

    st, corr = AnomalyStage(residual_config={"*": {"warmup": 60}}), IncidentCorrelator()
    a = full(st, corr)
    st.reset()
    corr.reset()
    b = full(st, corr)
    c = full(AnomalyStage(residual_config={"*": {"warmup": 60}}), IncidentCorrelator())
    assert a == b == c
    assert any(d["payload"]["code"] == "INCIDENT_OPEN" for d in a)


def test_short_warmup_preset():
    from zvezda.anomaly import SHORT_WARMUP_PRESET
    st = AnomalyStage(residual_config={"*": SHORT_WARMUP_PRESET})
    assert st.config_for("power.bus_5v").warmup == 300
    x = np.random.default_rng(12).normal(0, 1, 6000)
    x[4000:] += 1.0
    assert any(e.payload.code == "ANOM_CUSUM" for e in run(st, residual_envs("power.bus_5v", x)))


def test_periodic_baseline_channel_removes_orbit_residual_but_sees_faults():
    """Orbit-periodic model error (5x sensor noise) gives no alarm with the baseline, a 0.5 degC step does."""
    P = 600.0                                          # short "orbit" to keep the test fast
    rng = np.random.default_rng(2)
    t = np.arange(0, 6 * P, 1.0)
    x = 0.4 * np.sin(2 * np.pi * t / P) + rng.normal(0, 0.08, t.size)
    cfg = {"baseline_period_s": P, "baseline_settle_s": 60.0, "mean_track_s": 1800.0, "warmup": 300,
           "baseline_harmonics": 8,
           "whitener_sigma_inflation": 1.0}
    st = AnomalyStage(residual_config={"*": cfg})
    envs = [Envelope("ground.twin", SourceKind.GROUND, i + 1, int(tt * 1e6), Residual("thermal.fpga", float(v), 1.0, 0.0))
            for i, (tt, v) in enumerate(zip(t, x))]
    assert run(st, envs) == []
    plain = AnomalyStage(residual_config={"*": {"warmup": 300}})
    assert run(plain, envs) != []                     # the same residual without the baseline alarms
    y = x.copy()
    y[int(5 * P):] += 0.5
    envs = [Envelope("ground.twin", SourceKind.GROUND, i + 1, int(tt * 1e6), Residual("thermal.fpga", float(v), 1.0, 0.0))
            for i, (tt, v) in enumerate(zip(t, y))]
    out = run(AnomalyStage(residual_config={"*": cfg}), envs)
    assert out and out[0].t_aligned_us / 1e6 - 5 * P < 20
