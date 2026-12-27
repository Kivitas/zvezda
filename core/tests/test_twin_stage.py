"""TwinStage: predictions per step, residuals, hidden-load detection, determinism, performance."""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np
import pytest

from zvezda.messages import (
    Envelope,
    LoadCommand,
    PowerReading,
    Residual,
    SourceKind,
    ThermalReading,
    TwinPrediction,
)
from zvezda.twin import PowerModel, ThermalNetwork, TwinStage

SC = Path(__file__).resolve().parents[2] / "config" / "thermal" / "spacecraft.yaml"
MEASURED = ("fpga", "regulator", "battery", "mcu", "radio", "panel_pz", "structure")


def _env(seq: int, t_us: int, payload, source_id: str | None = None) -> Envelope:
    """Source ids as in the pipeline: probes ``sim.probe.<node>``, loads from the supervisor."""
    if source_id is None:
        if isinstance(payload, ThermalReading):
            source_id = f"sim.probe.{payload.node}"
        elif isinstance(payload, LoadCommand):
            source_id = "onboard.supervisor"
        else:
            source_id = "sim.plant"
    return Envelope(source_id=source_id, kind=SourceKind.SIM, seq=seq, t_aligned_us=t_us, payload=payload)


def make_stream(duration_s: float, fault_at_s: float | None = None, fault_w: float = 1.5, seed: int = 0,
                sensor_sigma: float = 0.1, thermal_rate_hz: float = 1.0) -> list[Envelope]:
    """Plant = same network, true loads = commanded + hidden extra on bus_5v after fault_at_s."""
    net = ThermalNetwork.from_yaml(SC)
    power = PowerModel.from_yaml(SC)
    env = net.environment
    rng = np.random.default_rng(seed)
    loads = power.nominal_loads()
    x = net.initial_state(18.0)
    out: list[Envelope] = []
    seq = 0
    for g, w in loads.items():
        seq += 1
        out.append(_env(seq, 0, LoadCommand(group=g, power_w=w)))
    n_steps = round(duration_s * 10)
    every = round(10 / thermal_rate_hz)
    for k in range(1, n_steps + 1):
        t_s = k * 0.1
        extra = {"bus_5v": fault_w} if fault_at_s is not None and t_s > fault_at_s else {}
        x = net.step(x, 0.1, power.node_heat_w(loads, extra), env, t_s - 0.1)
        t_us = k * 100_000
        if k % every == 0:
            temps = net.temps_c(x)
            for nid in MEASURED:
                seq += 1
                out.append(_env(seq, t_us, ThermalReading(node=nid, temp_c=temps[nid] + sensor_sigma *
                                                          float(rng.standard_normal()))))
            p = loads["bus_5v"] + extra.get("bus_5v", 0.0) + 0.02 * float(rng.standard_normal())
            seq += 1
            out.append(_env(seq, t_us, PowerReading(channel="bus_5v", voltage_v=5.0, current_a=p / 5.0,
                                                    power_w=p)))
    return out


def run(stage: TwinStage, stream: list[Envelope]) -> list[Envelope]:
    out: list[Envelope] = []
    for e in stream:
        out.extend(stage.process(e))
    return out


def residuals(out: list[Envelope], channel: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    rs = [(e.t_aligned_us / 1e6, e.payload.value, e.payload.sigma) for e in out
          if isinstance(e.payload, Residual) and e.payload.channel == channel]
    a = np.array(rs)
    return a[:, 0], a[:, 1], a[:, 2]


def test_predictions_every_step_and_contract_fields() -> None:
    stage = TwinStage.from_yaml(SC)
    out = run(stage, make_stream(10.0))
    preds = [e for e in out if isinstance(e.payload, TwinPrediction)]
    n_nodes = len(stage.net.nodes)
    assert len(preds) == 100 * n_nodes
    for e in preds[:n_nodes]:
        assert e.source_id == "ground.twin" and e.kind is SourceKind.GROUND
        assert e.payload.band_lo_c <= e.payload.temp_c <= e.payload.band_hi_c
        assert e.payload.horizon_s == 0.0
    seqs = [e.seq for e in out]
    assert seqs == sorted(seqs) and len(set(seqs)) == len(seqs)
    times = [e.t_aligned_us for e in preds]
    assert times == sorted(times)
    res = [e for e in out if isinstance(e.payload, Residual)]
    chans = {e.payload.channel for e in res}
    assert chans == {f"thermal.{n}" for n in MEASURED} | {"power.bus_5v"}
    assert all(e.payload.sigma > 0 for e in res)


def test_decimation() -> None:
    stage = TwinStage.from_yaml(SC, decimation=10)
    out = run(stage, make_stream(10.0))
    preds = [e for e in out if isinstance(e.payload, TwinPrediction)]
    assert len(preds) == 10 * len(stage.net.nodes)


def test_nominal_residuals_small() -> None:
    stage = TwinStage.from_yaml(SC)
    out = run(stage, make_stream(300.0))
    for nid in MEASURED:
        _, v, _ = residuals(out, f"thermal.{nid}")
        # twin and plant share the model: residual ~ sensor noise + initial-offset of unmeasured nodes
        assert np.mean(np.abs(v[-60:])) < 0.3, nid
    _, v, _s = residuals(out, "power.bus_5v")
    assert np.max(np.abs(v)) < 0.1


def test_residual_grows_under_unmodelled_load() -> None:
    stage = TwinStage.from_yaml(SC)
    out = run(stage, make_stream(900.0, fault_at_s=300.0, fault_w=1.5))
    t, v, s = residuals(out, "thermal.fpga")
    before = v[(t > 200) & (t <= 300)]
    early = v[(t > 360) & (t <= 420)]
    late = v[(t > 840)]
    assert abs(before.mean()) < 0.2
    assert early.mean() > before.mean() + 0.3
    assert late.mean() > early.mean() + 0.5          # keeps growing, not absorbed
    assert late.mean() / s[-1] > 2.0                 # vs model+sensor sigma (ensemble spread grows too)
    # the regulator heats too (extra rail current), and the power channel sees it directly
    _, vr, _ = residuals(out, "thermal.regulator")
    assert vr[-60:].mean() > 0.2
    tp, vp, _sp = residuals(out, "power.bus_5v")
    assert vp[tp > 310].mean() > 1.3


def test_gain_assimilation_absorbs_part_of_fault() -> None:
    """Documented trade-off: a constant-gain nudge shrinks the fault residual."""
    stream = make_stream(900.0, fault_at_s=300.0)
    open_loop = run(TwinStage.from_yaml(SC), stream)
    nudged = run(TwinStage.from_yaml(SC, assim_gain_per_s=1 / 120.0), stream)
    _, v0, _ = residuals(open_loop, "thermal.fpga")
    _, v1, _ = residuals(nudged, "thermal.fpga")
    assert v1[-60:].mean() < 0.7 * v0[-60:].mean()


def test_deterministic_and_reset() -> None:
    stream = make_stream(60.0, fault_at_s=20.0)
    s1 = TwinStage.from_yaml(SC)
    a = [e.to_dict() for e in run(s1, stream)]
    b = [e.to_dict() for e in run(TwinStage.from_yaml(SC), stream)]
    assert a == b
    s1.reset()
    c = [e.to_dict() for e in run(s1, stream)]
    assert a == c


def test_gap_is_crossed_stably() -> None:
    stage = TwinStage.from_yaml(SC)
    run(stage, make_stream(5.0))
    t_before = stage.t_us
    out = stage.process(_env(1, t_before + 3_600_000_000, ThermalReading(node="fpga", temp_c=20.0)))
    preds = [e for e in out if isinstance(e.payload, TwinPrediction)]
    assert len(preds) == len(stage.net.nodes)
    assert all(np.isfinite(e.payload.temp_c) for e in preds)
    assert stage.t_us == t_before + 3_600_000_000


def test_stage_forecast() -> None:
    stage = TwinStage.from_yaml(SC)
    run(stage, make_stream(30.0))
    fc = stage.forecast(900.0, ensemble=16)
    assert set(fc) == set(stage.net.node_ids)
    assert all(lo <= m <= hi for m, lo, hi in fc.values())
    fe = stage.forecast_from_ensemble(300.0)
    assert all(lo <= m <= hi for m, lo, hi in fe.values())


def test_stage_performance_10min_10hz() -> None:
    stream = make_stream(600.0, thermal_rate_hz=1.0)
    stage = TwinStage.from_yaml(SC)
    t0 = time.process_time()
    run(stage, stream)
    assert time.process_time() - t0 < 6.0


def test_secondary_source_gets_its_own_channel_and_never_moves_the_state() -> None:
    """thermal.<node> = primary probe only; an IR reading goes to thermal.<node>@ir_array."""
    stage = TwinStage.from_yaml(SC, assim_gain_per_s=1.0)
    stream = make_stream(20.0)
    out = run(stage, stream)
    before = stage.temps_c()["battery"]
    t = stage.t_us + 100_000
    ir = stage.process(_env(10**6, t, ThermalReading(node="battery", temp_c=before + 5.0), "sim.ir_array"))
    res = [e.payload for e in ir if isinstance(e.payload, Residual)]
    assert [r.channel for r in res] == ["thermal.battery@ir_array"]
    assert res[0].value == pytest.approx(5.0, abs=0.05)
    assert stage.temps_c()["battery"] == pytest.approx(before, abs=0.05)   # no nudge from IR
    assert {e.payload.channel for e in out if isinstance(e.payload, Residual)} == (
        {f"thermal.{n}" for n in MEASURED} | {"power.bus_5v"})
    # an IR reading first in the init window does not set the initial state either
    s2 = TwinStage.from_yaml(SC)
    s2.process(_env(1, 0, ThermalReading(node="fpga", temp_c=50.0), "sim.ir_array"))
    s2.process(_env(2, 100_000, ThermalReading(node="fpga", temp_c=21.0)))
    assert s2.temps_c()["fpga"] == pytest.approx(21.0, abs=0.1)


def test_only_supervisor_load_commands_are_applied() -> None:
    """A request the supervisor blocked (e.g. a ground what-if) must not change the twin's loads."""
    stage = TwinStage.from_yaml(SC)
    stage.process(_env(1, 0, LoadCommand(group="bus_5v", power_w=9.0), "ground.ops"))
    assert stage.loads["bus_5v"] == pytest.approx(2.0)
    stage.process(_env(2, 100_000, LoadCommand(group="bus_5v", power_w=1.0)))
    assert stage.loads["bus_5v"] == pytest.approx(1.0)
    anyone = TwinStage.from_yaml(SC, load_sources=None)
    anyone.process(_env(1, 0, LoadCommand(group="bus_5v", power_w=9.0), "ground.ops"))
    assert anyone.loads["bus_5v"] == pytest.approx(9.0)
