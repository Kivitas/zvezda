import numpy as np
import pytest
from test_anomaly_helpers import DT_US, ar1, merge, power_env, residual_envs, thermal_env

from zvezda.anomaly import AnomalyStage, IncidentCorrelator, ResidualChannelConfig, cusum_arl1, design_cusum
from zvezda.messages import Envelope, Event, SourceKind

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
        envs.append(thermal_env("regulator", temp, i + 1, t))
        envs.append(power_env("bus_5v", 2.0 + 0.01 * rng.normal(), i + 1, t))
    return envs


def test_plausibility_checks():
    out = run(AnomalyStage(), _readings_with_faults())
    codes = [e.payload.code for e in out]
    assert all(e.payload.level == "L0" for e in out)
    gap = [e.payload for e in out if e.payload.code == "PLAUS_SEQ_GAP"]
    assert [(g.channel, g.subsystem, g.data["stat"]) for g in gap] == [
        ("sim.thermal", "thermal", 3.0), ("sim.power", "power", 3.0)]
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
    assert codes.count("PLAUS_RANGE") == 1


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
