"""Synthetic incidents for tests, demos and scoring sanity checks.

Builds envelopes that look like the twin + anomaly pipeline output (Residual,
ThermalReading, PowerReading, LoadCommand, TwinPrediction, ModeChange, Event)
for one or more injected faults, using only ``zvezda.messages``. A simple
two-sided CUSUM stands in for the anomaly engine. Deterministic for a seed.

This is NOT the physics twin: shapes are hand-made to match each signature's
qualitative description so the autopsy can be tested in isolation.
"""
from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np

from zvezda.messages import (
    Envelope,
    Event,
    LoadCommand,
    Mode,
    ModeChange,
    PowerReading,
    Residual,
    Severity,
    SourceKind,
    ThermalReading,
    TwinPrediction,
)

NODES = ("structure", "battery", "regulator", "mcu", "fpga", "radio", "payload", "radiator",
         "panel_pz", "panel_nz", "panel_px", "panel_nx")
EXTERIOR = ("radiator", "panel_pz", "panel_nz", "panel_px", "panel_nx")
BUS_NODES = {"bus_5v": ("fpga", "radio"), "bus_3v3": ("mcu", "fpga"), "payload": ("payload",)}
COMMANDED = {"bus_5v": 6.2, "bus_3v3": 2.0, "payload": 1.5}
SIGMA_T = 0.25
SIGMA_IR = 0.5
SIGMA_P = 0.05
T_BASE_US = 1_000_000_000

DEFAULTS: dict[str, dict[str, Any]] = {
    "parasitic_load": {"target": "bus_5v", "magnitude": 1.7},
    "heatsink_degraded": {"target": "fpga", "magnitude": 6.0},
    "probe_drift": {"target": "mcu", "magnitude": 0.03},
    "sensor_stuck": {"target": "mcu", "magnitude": 0.0},
    "sensor_noise_burst": {"target": "radio", "magnitude": 10.0},
    "sensor_dropout": {"target": "regulator", "magnitude": 20.0},
    "battery_resistance_rise": {"target": "battery", "magnitude": 4.0},
    "regulator_efficiency_drop": {"target": "regulator", "magnitude": 6.0},
    "environment": {"target": "exterior", "magnitude": 5.0},
    "harness_short": {"target": "bus_3v3", "magnitude": 1.2},     # NOT in the library
}


@dataclass
class SynthIncident:
    """A generated incident ready for ``Autopsy.build``."""

    events: list[Envelope]
    context: list[Envelope]
    meta: dict[str, Any]
    truth: list[dict[str, Any]]


def _sat(dt: np.ndarray, tau: float) -> np.ndarray:
    return np.where(dt > 0, 1.0 - np.exp(-np.clip(dt, 0, None) / tau), 0.0)


def make_incident(faults: str | Mapping[str, Any] | Sequence[str | Mapping[str, Any]], seed: int = 0,
                  duration_s: float = 700.0, onset_s: float = 200.0, dt_s: float = 1.0,
                  ir_nodes: Sequence[str] = ("fpga", "mcu", "battery", "regulator"),
                  incident_id: str = "INC-0001", reveal: bool = True) -> SynthIncident:
    """Generate one incident with the given fault(s) injected at ``onset_s``."""
    if isinstance(faults, (str, Mapping)):
        faults = [faults]
    specs: list[dict[str, Any]] = []
    for f in faults:
        d = {"fault": f} if isinstance(f, str) else dict(f)
        specs.append({**DEFAULTS.get(d["fault"], {}), **d})
    rng = np.random.default_rng(seed)
    t_s = np.arange(0.0, duration_s, dt_s)
    n = t_s.size
    t_us = (T_BASE_US + np.round(t_s * 1e6)).astype(np.int64)
    dt = t_s - onset_s
    twin = {nd: 20.0 + 5.0 * np.sin(2 * np.pi * t_s / 5400.0 + i) for i, nd in enumerate(NODES)}
    res_t = {nd: np.zeros(n) for nd in NODES}            # true temperature - twin
    probe_off = {nd: np.zeros(n) for nd in NODES}        # probe error (not real heat)
    noise_mult = {nd: np.ones(n) for nd in NODES}
    stuck_from: dict[str, int] = {}
    gaps: dict[str, tuple[float, float]] = {}
    cmd = {g: np.full(n, w) for g, w in COMMANDED.items()}
    res_p = {g: np.zeros(n) for g in COMMANDED}
    plaus_extra: list[tuple[float, str, str]] = []

    for sp in specs:
        f, tgt, mag = sp["fault"], sp.get("target"), float(sp.get("magnitude", 0.0))
        if f == "parasitic_load":
            res_p[tgt] += np.where(dt >= 0, mag, 0.0)
            for nd in BUS_NODES[tgt]:
                res_t[nd] += 3.0 * mag * _sat(dt, 120.0)
            res_t["regulator"] += 2.0 * mag * _sat(dt, 40.0)
        elif f == "heatsink_degraded":
            res_t[tgt] += mag * _sat(dt, 150.0)
        elif f == "probe_drift":
            probe_off[tgt] += np.where(dt > 0, mag * dt, 0.0)
        elif f == "sensor_stuck":
            stuck_from[tgt] = int(np.searchsorted(t_s, onset_s))
            plaus_extra.append((onset_s + 60.0, "PLAUS_STUCK", f"thermal.{tgt}"))
        elif f == "sensor_noise_burst":
            noise_mult[tgt] = np.where((dt >= 0) & (dt < 90.0), mag, 1.0)
        elif f == "sensor_dropout":
            gaps[tgt] = (onset_s, onset_s + mag)
            plaus_extra.append((onset_s + mag, "PLAUS_SEQ_GAP", f"probe_{tgt}"))
        elif f == "battery_resistance_rise":
            cmd["bus_5v"] = np.where(dt >= -30.0, 8.0, COMMANDED["bus_5v"])
            res_p["bus_5v"] += np.where(dt >= 0, 0.35, 0.0)
            res_t["battery"] += mag * _sat(dt, 200.0)
        elif f == "regulator_efficiency_drop":
            res_t["regulator"] += mag * _sat(dt, 60.0)
            res_p["bus_5v"] += np.where(dt >= 0, 0.4, 0.0)
            res_p["bus_3v3"] += np.where(dt >= 0, 0.15, 0.0)
        elif f == "environment":
            for nd in EXTERIOR:
                res_t[nd] += mag * _sat(dt, 60.0)
            res_t["structure"] += 0.4 * mag * _sat(dt, 200.0)
        elif f == "harness_short":
            res_p[tgt] -= np.where(dt >= 0, mag, 0.0)
            res_t["mcu"] -= 3.0 * _sat(dt, 90.0)
            plaus_extra.append((onset_s + 15.0, "PLAUS_RANGE", "thermal.radio"))
        else:
            raise ValueError(f"unknown synthetic fault {f!r}")

    ctx: list[Envelope] = []
    seq: dict[str, int] = {}

    def env(src: str, t: int, payload: Any, kind: SourceKind = SourceKind.SIM) -> Envelope:
        seq[src] = seq.get(src, 0) + 1
        return Envelope(source_id=src, kind=kind, seq=seq[src], t_aligned_us=int(t), payload=payload)

    for g, w in COMMANDED.items():
        ctx.append(env("onboard.supervisor", t_us[0], LoadCommand(group=g, power_w=w)))
        ch = np.flatnonzero(np.diff(cmd[g]) != 0)
        for i in ch:
            ctx.append(env("onboard.supervisor", t_us[i + 1], LoadCommand(group=g, power_w=float(cmd[g][i + 1]))))

    residual_series: dict[str, tuple[np.ndarray, np.ndarray, float]] = {}
    for nd in NODES:
        meas = twin[nd] + res_t[nd] + probe_off[nd] + rng.normal(0.0, SIGMA_T, n) * noise_mult[nd]
        if nd in stuck_from:
            meas[stuck_from[nd]:] = round(float(meas[stuck_from[nd]]), 2)
        ir = twin[nd] + res_t[nd] + rng.normal(0.0, SIGMA_IR, n)
        res = meas - twin[nd]
        valid = np.ones(n, dtype=bool)
        if nd in gaps:
            a, b = gaps[nd]
            valid = ~((t_s >= a) & (t_s < b))
        residual_series[f"thermal.{nd}"] = (res, valid, SIGMA_T)
        band = 1.645 * SIGMA_T
        for i in range(n):
            if valid[i]:
                ctx.append(env(f"probe_{nd}", t_us[i], ThermalReading(node=nd, temp_c=float(meas[i]))))
                ctx.append(env("twin", t_us[i], Residual(channel=f"thermal.{nd}", value=float(res[i]),
                                                         sigma=SIGMA_T, whitened=float(res[i] / SIGMA_T)),
                               SourceKind.GROUND))
            ctx.append(env("twin", t_us[i], TwinPrediction(node=nd, temp_c=float(twin[nd][i]),
                                                           band_lo_c=float(twin[nd][i] - band),
                                                           band_hi_c=float(twin[nd][i] + band)),
                           SourceKind.GROUND))
            if nd in ir_nodes and i % 5 == 0:
                ctx.append(env("ir_array", t_us[i], ThermalReading(node=nd, temp_c=float(ir[i]))))
    for g in COMMANDED:
        meas_p = cmd[g] + res_p[g] + rng.normal(0.0, SIGMA_P, n)
        res = meas_p - cmd[g]
        residual_series[f"power.{g}"] = (res, np.ones(n, dtype=bool), SIGMA_P)
        for i in range(n):
            v = 5.0 if g != "bus_3v3" else 3.3
            ctx.append(env(f"ina_{g}", t_us[i], PowerReading(channel=g, voltage_v=v, current_a=float(meas_p[i] / v),
                                                             power_w=float(meas_p[i]))))
            ctx.append(env("twin", t_us[i], Residual(channel=f"power.{g}", value=float(res[i]), sigma=SIGMA_P,
                                                     whitened=float(res[i] / SIGMA_P)), SourceKind.GROUND))

    events: list[Envelope] = []
    for ch, (res, valid, sigma) in sorted(residual_series.items()):
        events += _cusum_events(ch, t_us, res / sigma, valid, env)
    for ch, (res, valid, sigma) in sorted(residual_series.items()):
        if not ch.startswith("thermal."):
            continue
        z = res / sigma
        d = np.abs(np.diff(z))
        for i in np.flatnonzero((d > 12.0) & valid[1:] & valid[:-1])[:20]:
            events.append(env("anomaly", t_us[i + 1], Event(
                code="PLAUS_RATE", severity=Severity.LOW, subsystem="thermal", channel=ch,
                message=f"PLAUS_RATE on {ch}", level="L0",
                data={"stat": float(d[i] * sigma), "threshold": 3.0, "direction": "+", "first_t_us": int(t_us[i])}),
                SourceKind.GROUND))
    for ts_, code, ch in plaus_extra:
        i = int(np.searchsorted(t_s, ts_))
        events.append(env("anomaly", t_us[min(i, n - 1)], Event(
            code=code, severity=Severity.LOW, subsystem=ch.split(".", 1)[0], channel=ch,
            message=f"{code} on {ch}", level="L0",
            data={"stat": 1.0, "threshold": 1.0, "direction": "", "first_t_us": int(t_us[min(i, n - 1)])}),
            SourceKind.GROUND))
    events.sort(key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
    if events:
        t_open = events[0].t_aligned_us
        events.insert(0, env("correlator", t_open, Event(
            code="INCIDENT_OPEN", severity=Severity.MEDIUM, subsystem="ground", channel=events[0].payload.channel,
            message=f"OPEN {incident_id}", data={"incident_id": incident_id}), SourceKind.GROUND))
        if any(sp["fault"] == "parasitic_load" for sp in specs):
            t_fd = t_open + 12_000_000
            ctx.append(env("supervisor", t_fd, Event(code="FDIR_LOAD_SHED", severity=Severity.HIGH, subsystem="fdir",
                                                     channel="power.bus_5v", message="load shed: payload off",
                                                     level="L2")))
            ctx.append(env("supervisor", t_fd, ModeChange(from_mode=Mode.NOMINAL, to_mode=Mode.SAFE,
                                                          reason="power vs commanded load")))
    t_inj = int(T_BASE_US + onset_s * 1e6)
    for sp in specs:
        ctx.append(env("fault_lab", t_inj, Event(code="FAULT_INJECTED", severity=Severity.INFO, subsystem="sim",
                                                 channel=str(sp.get("target", "")), message=f"inject {sp['fault']}",
                                                 data=dict(sp))))
    ctx.sort(key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
    truth = [{"fault": sp["fault"], "target": sp.get("target"), "magnitude": sp.get("magnitude")} for sp in specs]
    meta = {"incident_id": incident_id, "config_hash": "3f9a1c0", "git_sha": "8d21e07",
            "recording": f"synth-{seed}.mcap", "ground_truth": truth, "reveal": reveal}
    return SynthIncident(events=events, context=ctx, meta=meta, truth=truth)


def _cusum_events(ch: str, t_us: np.ndarray, z: np.ndarray, valid: np.ndarray, env: Any,
                  k: float = 0.5, h: float = 10.0, holdoff_s: float = 60.0) -> list[Envelope]:
    out: list[Envelope] = []
    sp = sm = 0.0
    start_p = start_m = int(t_us[0])
    hold_until = -1
    for i in range(z.size):
        if not valid[i] or t_us[i] < hold_until:
            continue
        if sp == 0.0:
            start_p = int(t_us[i])
        if sm == 0.0:
            start_m = int(t_us[i])
        sp = max(0.0, sp + z[i] - k)
        sm = max(0.0, sm - z[i] - k)
        for stat, d, start in ((sp, "+", start_p), (sm, "-", start_m)):
            if stat > h:
                sub = ch.split(".", 1)[0]
                out.append(env("anomaly", t_us[i], Event(
                    code="ANOM_CUSUM", severity=Severity.MEDIUM, subsystem=sub, channel=ch,
                    message=f"CUSUM {d} alarm on {ch}: stat {stat:.2f} > {h:.2f}", level="L3",
                    data={"stat": float(stat), "threshold": h, "direction": d, "first_t_us": start,
                          "detector": "cusum"}), SourceKind.GROUND))
                sp = sm = 0.0
                hold_until = int(t_us[i] + holdoff_s * 1e6)
                break
    return out
