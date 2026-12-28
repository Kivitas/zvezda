"""Held-out autopsy evaluation (plan.md §8.3, §13).

Evaluates ``zvezda.autopsy.Autopsy`` and ``zvezda.autopsy.scoring.score`` against the
held-out YAML suites in ``scenarios/held_out/``:

* ``single_plant.yaml`` — full-physics runs through ``Plant`` + ``Supervisor`` +
  ``TcService`` + ``GroundSegment`` (``TwinStage`` + ``AnomalyStage`` +
  ``IncidentCorrelator`` + ``AutopsyService``), reported separately from synthetic cases.
* ``single_synth.yaml`` — single faults across all 9 signature classes, including
  near-detection-floor magnitudes, with independent AR(1) coloured noise and probe bias.
* ``compound.yaml`` — simultaneous dual-fault incidents (strict top-3 requires BOTH
  true faults inside the top 3).
* ``out_of_library.yaml`` — failure modes absent from ``config/autopsy/signatures.yaml``
  (``harness_short``, ``thermal_blanket_tear``, ``adc_ref_drift``), scored against
  ``UNKNOWN``.

Anti-circularity note: the held-out suites use distinct targets, signs, seeds, onsets,
and near-floor magnitudes from ``scenarios/*.yaml``; synthetic incidents inject AR(1)
autocorrelated residual noise and random per-channel biases rather than pure i.i.d.
white noise; out-of-library faults are generated independently of ``synth.py`` where
needed; and ``single_plant.yaml`` runs the real RC thermal/power physics engine.
No signature weights are tuned on the held-out suites.
"""
from __future__ import annotations

from collections import defaultdict
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from zvezda.anomaly import SHORT_WARMUP_PRESET
from zvezda.anomaly.whitening import Whitener
from zvezda.autopsy import UNKNOWN, Autopsy, IncidentReport, score
from zvezda.autopsy.synth import (
    COMMANDED,
    NODES,
    SIGMA_IR,
    SIGMA_P,
    SIGMA_T,
    T_BASE_US,
    _cusum_events,
    make_incident,
)
from zvezda.fdir import Supervisor
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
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
from zvezda.pipeline import HEARTBEAT_SOURCE, TRUTH_SOURCE, GroundSegment
from zvezda.record import config_hash, git_sha
from zvezda.sim.plant import REPO_ROOT, SPACECRAFT_YAML, Plant
from zvezda.tc import TcService

HELD_OUT_DIR = REPO_ROOT / "scenarios" / "held_out"
#: Sub-second offsets per 1 s that hit every Plant sensor cadence (probe .0, power .2/.7, IR .5).
_SUBSTEP_OFFSETS_US = (0, 200_000, 500_000, 700_000)
#: Twin overrides used for ``single_plant`` pipeline evaluation (faster than production TWIN_OVERRIDES).
PIPELINE_TWIN_OVERRIDES: dict[str, Any] = {"step_s": 0.5, "decimation": 2, "ensemble": 4}
AUTOPSY_CONFIG_FILES: tuple[Path, ...] = (
    SPACECRAFT_YAML,
    REPO_ROOT / "config" / "autopsy" / "signatures.yaml",
)
#: Out-of-library faults generated directly in this module, independent of ``zvezda.autopsy.synth``.
CUSTOM_UNKNOWN_FAULTS: frozenset[str] = frozenset({
    "harness_short",
    "thermal_blanket_tear",
    "adc_ref_drift",
})


@dataclass
class AutopsyEvalResult:
    """Structured result of the held-out autopsy evaluation."""

    overall: dict[str, Any]
    by_suite: dict[str, dict[str, Any]]
    by_tier: dict[str, dict[str, Any]]
    cases: list[dict[str, Any]]
    config_hash: str
    config_files: list[str]
    git_sha: str
    library_hash: str
    twin_overrides: dict[str, Any]
    perturbation_spec: dict[str, float]

    def to_dict(self) -> dict[str, Any]:
        """JSON-serialisable dictionary."""
        return {
            "overall": self.overall,
            "by_suite": self.by_suite,
            "by_tier": self.by_tier,
            "cases": self.cases,
            "config_hash": self.config_hash,
            "config_files": self.config_files,
            "git_sha": self.git_sha,
            "library_hash": self.library_hash,
            "twin_overrides": self.twin_overrides,
            "perturbation_spec": self.perturbation_spec,
        }


#: AR(1) coloured noise and bias parameters added to synthetic raw readings in held-out evaluation.
PERTURBATION_SPEC: dict[str, float] = {
    "thermal_ar1_phi": 0.75,
    "thermal_ar1_sigma_c": 0.12,
    "thermal_bias_sigma_c": 0.08,
    "ir_ar1_phi": 0.70,
    "ir_ar1_sigma_c": 0.14,
    "ir_bias_sigma_c": 0.10,
    "power_ar1_phi": 0.65,
    "power_ar1_sigma_w": 0.025,
    "power_bias_sigma_w": 0.015,
}


def _load_suites(directory: Path) -> list[dict[str, Any]]:
    suites = []
    for path in sorted(directory.glob("*.yaml")):
        with open(path, encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        data["_path"] = str(path.relative_to(REPO_ROOT) if path.is_relative_to(REPO_ROOT) else path)
        suites.append(data)
    return suites


def _run_pipeline_case(case: Mapping[str, Any], meta_base: Mapping[str, Any]) -> tuple[IncidentReport | None, list[str]]:
    """Run one case through real Plant + Supervisor + TcService + GroundSegment."""
    seed = int(case["seed"])
    preroll_s = float(case.get("preroll_s", 360.0))
    duration_s = float(case.get("duration_s", 600.0))
    onset_s = float(case.get("onset_s", 120.0))
    faults = [dict(f) for f in case["faults"]]
    truth_labels = [str(f["fault"]) for f in faults]

    # Guard against Plant.on_event's name-only FAULT_CLEAR if same-type faults have different durations.
    by_type_durs: dict[str, set[float | None]] = defaultdict(set)
    for f in faults:
        dur = None if f.get("duration_s") is None else float(f["duration_s"])
        by_type_durs[str(f["fault"])].add(dur)
    for fname, durs in by_type_durs.items():
        if len(durs) > 1:
            raise ValueError(
                f"case {case['id']}: multiple {fname!r} faults with differing durations "
                "cannot be cleared independently by Plant.on_event"
            )

    plant = Plant(seed, SPACECRAFT_YAML)
    sup = Supervisor.from_config(SPACECRAFT_YAML)
    tc = TcService(sup)
    ground = GroundSegment(
        SPACECRAFT_YAML,
        anomaly_preset=SHORT_WARMUP_PRESET,
        meta={**meta_base, "recording": f"held_out:{case['id']}"},
        twin_overrides=PIPELINE_TWIN_OVERRIDES,
    )

    preroll_us = round(preroll_s * 1e6)
    end_us = preroll_us + round(duration_s * 1e6)
    inject_us = preroll_us + round(onset_s * 1e6)

    # Boot supervisor & initial nominal loads
    onboard: list[Envelope] = []
    onboard.extend(sup.tick(0))
    for g, w in sorted(sup.limits.nominal_w.items()):
        onboard.extend(sup.command_load(g, w, 0, authorised=True)[1])
    for e in onboard:
        plant.on_envelope(e)
        ground.process(e)

    hb_seq = 0
    injected = False
    cleared_types: set[str] = set()
    total_s = int(np.ceil(preroll_s + duration_s))

    for sec in range(total_s + 1):
        for off in _SUBSTEP_OFFSETS_US:
            t_us = sec * 1_000_000 + off
            if t_us > end_us:
                break
            step_envs: list[Envelope] = []
            if off == 0:
                hb = Envelope(HEARTBEAT_SOURCE, SourceKind.GROUND, hb_seq, t_us,
                              Housekeeping({"ground_heartbeat": 1.0}))
                hb_seq += 1
                step_envs.append(hb)
                step_envs.extend(sup.process(hb))
            if not injected and t_us >= inject_us:
                injected = True
                for f in faults:
                    fargs = {"fault": str(f["fault"]), "target": str(f.get("target", "")),
                             "magnitude": float(f.get("magnitude", 0.0))}
                    _, tc_envs = tc.submit("FAULT_INJECT", fargs, t_us, "execute")
                    step_envs.extend(tc_envs)
            for f in faults:
                fname = str(f["fault"])
                dur = f.get("duration_s")
                if dur and fname not in cleared_types and t_us >= inject_us + round(float(dur) * 1e6):
                    cleared_types.add(fname)
                    _, tc_envs = tc.submit("FAULT_CLEAR", {"fault": fname}, t_us, "execute")
                    step_envs.extend(tc_envs)
            step_envs.extend(sup.tick(t_us))
            step_envs.extend(tc.tick(t_us))
            for e in step_envs:
                plant.on_envelope(e)
            sensors = plant.step(t_us)
            step_envs.extend(sensors)
            for s in sensors:
                if s.source_id != TRUTH_SOURCE:
                    resp = sup.process(s)
                    for r in resp:
                        plant.on_envelope(r)
                    step_envs.extend(resp)
            for e in step_envs:
                ground.process(e)

    ground.flush(end_us)
    reports = list(ground.autopsy.reports.values())
    if not reports:
        return None, truth_labels

    # If multiple incidents formed (e.g., transient + persistent), pick the one covering the
    # fault channel with the largest number of distinct channels, breaking ties by earliest t0.
    targets = {str(f.get("target", "")) for f in faults}

    def _rank_key(rep: IncidentReport) -> tuple[int, int, int]:
        chans = {ch for c in rep.components for ch in c["channels"]}
        hits_target = int(any(any(tgt and tgt in ch for tgt in targets) for ch in chans))
        return (hits_target, len(chans), -rep.t0_us)

    best = max(reports, key=_rank_key)
    return best, truth_labels


def _ar1_noise(rng: np.random.Generator, n: int, phi: float, sigma: float) -> np.ndarray:
    """Stationary AR(1) noise with marginal standard deviation ``sigma``."""
    innov = sigma * np.sqrt(max(1.0 - phi * phi, 1e-6))
    x = np.empty(n, dtype=float)
    x[0] = rng.normal(0.0, sigma)
    for i in range(1, n):
        x[i] = phi * x[i - 1] + rng.normal(0.0, innov)
    return x


def _add_coloured_perturbation(
    events: list[Envelope],
    context: list[Envelope],
    seed: int,
    *,
    stuck_nodes: frozenset[str] = frozenset(),
    onset_us: int = 0,
    cusum_h: float = 12.65,
) -> tuple[list[Envelope], list[Envelope]]:
    """Perturb raw readings with AR(1) noise + bias, recompute residuals, and re-run detectors.

    Unlike perturbing residuals alone, this mutates the underlying ``ThermalReading`` (probe
    and IR) and ``PowerReading`` envelopes, keeps stuck probes flat after ``onset_us``,
    recomputes every ``Residual`` consistently against ``TwinPrediction`` / ``LoadCommand``,
    and re-runs CUSUM and ``PLAUS_RATE`` detection so events, residuals, cross-checks, and
    measured facts are mutually consistent.
    """
    rng = np.random.default_rng([seed, 0xA070])
    ps = PERTURBATION_SPEC
    n_buf = 2000

    t_drift = {
        nd: _ar1_noise(rng, n_buf, ps["thermal_ar1_phi"], ps["thermal_ar1_sigma_c"])
        + float(rng.normal(0.0, ps["thermal_bias_sigma_c"]))
        for nd in NODES
    }
    ir_drift = {
        nd: _ar1_noise(rng, n_buf, ps["ir_ar1_phi"], ps["ir_ar1_sigma_c"])
        + float(rng.normal(0.0, ps["ir_bias_sigma_c"]))
        for nd in NODES
    }
    p_drift = {
        g: _ar1_noise(rng, n_buf, ps["power_ar1_phi"], ps["power_ar1_sigma_w"])
        + float(rng.normal(0.0, ps["power_bias_sigma_w"]))
        for g in COMMANDED
    }

    # Index twin predictions and commanded loads so residuals are recomputed from perturbed raw values.
    twin_ref: dict[tuple[str, int], float] = {}
    loads_by_group: dict[str, list[tuple[int, float]]] = defaultdict(list)
    for e in context:
        p = e.payload
        if isinstance(p, TwinPrediction) and p.horizon_s == 0.0:
            twin_ref[(p.node, e.t_aligned_us)] = float(p.temp_c)
        elif isinstance(p, LoadCommand) and e.source_id == "onboard.supervisor":
            loads_by_group[p.group].append((e.t_aligned_us, float(p.power_w)))
    for rows in loads_by_group.values():
        rows.sort(key=lambda x: x[0])

    def _commanded_at(group: str, t_us: int) -> float:
        val = COMMANDED[group]
        for lt, lw in loads_by_group.get(group, ()):
            if lt <= t_us:
                val = lw
            else:
                break
        return val

    # Step 1: perturb raw readings (preserving frozen post-onset stuck probes).
    idx_t: dict[str, int] = {}
    idx_ir: dict[str, int] = {}
    idx_p: dict[str, int] = {}
    new_probe_val: dict[tuple[str, int], float] = {}
    new_power_val: dict[tuple[str, int], float] = {}
    new_ctx_raw: list[Envelope] = []
    for e in context:
        p = e.payload
        if isinstance(p, ThermalReading) and e.source_id.startswith("probe_"):
            nd = p.node
            if nd in t_drift and not (nd in stuck_nodes and e.t_aligned_us >= onset_us):
                k = idx_t.get(nd, 0) % n_buf
                idx_t[nd] = k + 1
                temp = float(p.temp_c + t_drift[nd][k])
            else:
                temp = float(p.temp_c)
            new_probe_val[(nd, e.t_aligned_us)] = temp
            new_ctx_raw.append(Envelope(
                source_id=e.source_id, kind=e.kind, seq=e.seq, t_aligned_us=e.t_aligned_us,
                payload=ThermalReading(node=nd, temp_c=temp),
            ))
        elif isinstance(p, ThermalReading) and e.source_id == "ir_array":
            nd = p.node
            k = idx_ir.get(nd, 0) % n_buf
            idx_ir[nd] = k + 1
            temp = float(p.temp_c + (ir_drift[nd][k] if nd in ir_drift else 0.0))
            new_ctx_raw.append(Envelope(
                source_id=e.source_id, kind=e.kind, seq=e.seq, t_aligned_us=e.t_aligned_us,
                payload=ThermalReading(node=nd, temp_c=temp),
            ))
        elif isinstance(p, PowerReading):
            g = p.channel
            k = idx_p.get(g, 0) % n_buf
            idx_p[g] = k + 1
            pw = float(p.power_w + (p_drift[g][k] if g in p_drift else 0.0))
            new_power_val[(g, e.t_aligned_us)] = pw
            cur = pw / p.voltage_v if p.voltage_v else p.current_a
            new_ctx_raw.append(Envelope(
                source_id=e.source_id, kind=e.kind, seq=e.seq, t_aligned_us=e.t_aligned_us,
                payload=PowerReading(channel=g, voltage_v=p.voltage_v, current_a=cur, power_w=pw),
            ))
        else:
            new_ctx_raw.append(e)

    # Step 2: recompute every Residual from the perturbed raw readings.
    res_series: dict[str, list[tuple[int, float, float]]] = defaultdict(list)
    new_ctx: list[Envelope] = []
    for e in new_ctx_raw:
        p = e.payload
        if isinstance(p, Residual):
            if p.channel.startswith("thermal."):
                nd = p.channel.split(".", 1)[1]
                key = (nd, e.t_aligned_us)
                if key in new_probe_val and key in twin_ref:
                    val = new_probe_val[key] - twin_ref[key]
                else:
                    val = float(p.value)
            elif p.channel.startswith("power."):
                g = p.channel.split(".", 1)[1]
                key = (g, e.t_aligned_us)
                if key in new_power_val:
                    val = new_power_val[key] - _commanded_at(g, e.t_aligned_us)
                else:
                    val = float(p.value)
            else:
                val = float(p.value)
            whit = val / p.sigma if p.sigma > 0 else 0.0
            res_series[p.channel].append((e.t_aligned_us, val, float(p.sigma)))
            new_ctx.append(Envelope(
                source_id=e.source_id, kind=e.kind, seq=e.seq, t_aligned_us=e.t_aligned_us,
                payload=Residual(channel=p.channel, value=val, sigma=p.sigma, whitened=whit),
            ))
        else:
            new_ctx.append(e)

    # Step 3: drop stale residual-derived alarms and re-run CUSUM + PLAUS_RATE on perturbed residuals.
    kept_events: list[Envelope] = []
    inc_id = "INC-0001"
    for e in events:
        p = e.payload
        if not isinstance(p, Event):
            continue
        if p.code == "INCIDENT_OPEN":
            inc_id = str(p.data.get("incident_id", inc_id))
            continue
        if p.code in ("ANOM_CUSUM", "ANOM_EWMA", "PLAUS_RATE"):
            continue
        kept_events.append(e)

    seq: dict[str, int] = {"anomaly": 1000, "correlator": 1}

    def env(src: str, t: int, payload: Any, kind: SourceKind = SourceKind.SIM) -> Envelope:
        seq[src] = seq.get(src, 0) + 1
        return Envelope(source_id=src, kind=kind, seq=seq[src], t_aligned_us=int(t), payload=payload)

    new_events = list(kept_events)
    for ch, rows in sorted(res_series.items()):
        rows.sort(key=lambda x: x[0])
        if not rows:
            continue
        t_us = np.array([r[0] for r in rows], dtype=np.int64)
        vals = np.array([r[1] for r in rows], dtype=float)
        sigs = np.array([r[2] for r in rows], dtype=float)
        z_raw = np.where(sigs > 0, vals / sigs, 0.0)
        # Prewhiten using the real AR(1) Whitener fitted on clean pre-onset samples (matching
        # AnomalyStage + SHORT_WARMUP_PRESET sigma inflation = 1.08), so realistic coloured noise
        # does not trigger un-whitened false alarms across healthy channels.
        pre_mask = t_us < onset_us if onset_us > 0 else np.zeros(t_us.size, dtype=bool)
        if int(np.sum(pre_mask)) >= 30:
            mu, phi, sig_e = Whitener.fit(vals[pre_mask], center=True, min_sigma=1e-9)
            w = Whitener(warmup=int(np.sum(pre_mask)), center=True, sigma_inflation=1.08)
            w.set_model(mu, phi, sig_e, prev=float(vals[pre_mask][-1]))
            z_det = np.zeros_like(vals)
            for i in range(vals.size):
                if pre_mask[i]:
                    continue
                if i > 0 and t_us[i] - t_us[i - 1] > 10_000_000:
                    w.restart()
                zi = w.update(float(vals[i]))
                z_det[i] = 0.0 if zi is None else zi
        else:
            z_det = z_raw
        valid = np.ones(z_det.size, dtype=bool)
        new_events.extend(_cusum_events(ch, t_us, z_det, valid, env, h=cusum_h))
        if ch.startswith("thermal.") and z_raw.size > 1:
            dt_us = np.diff(t_us)
            dz = np.abs(np.diff(z_raw))
            hits = np.flatnonzero((dz > 12.0) & (dt_us <= 1_500_000))
            for i in hits[:20]:
                new_events.append(env("anomaly", int(t_us[i + 1]), Event(
                    code="PLAUS_RATE", severity=Severity.LOW, subsystem="thermal", channel=ch,
                    message=f"PLAUS_RATE on {ch}", level="L0",
                    data={"stat": float(dz[i] * sigs[i + 1]), "threshold": 3.0, "direction": "+",
                          "first_t_us": int(t_us[i])}),
                    SourceKind.GROUND))

    new_events.sort(key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
    if new_events:
        t_open = new_events[0].t_aligned_us
        new_events.insert(0, env("correlator", t_open, Event(
            code="INCIDENT_OPEN", severity=Severity.MEDIUM, subsystem="ground",
            channel=new_events[0].payload.channel, message=f"OPEN {inc_id}",
            data={"incident_id": inc_id}), SourceKind.GROUND))
    new_ctx.sort(key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
    return new_events, new_ctx


def _make_custom_unknown(
    case: Mapping[str, Any],
    meta_base: Mapping[str, Any],
) -> tuple[list[Envelope], list[Envelope], dict[str, Any], list[dict[str, Any]]]:
    """Generate out-of-library incidents independently of ``zvezda.autopsy.synth.make_incident``."""
    sp = dict(case["faults"][0])
    fault = str(sp["fault"])
    target = str(sp.get("target", ""))
    mag = float(sp.get("magnitude", 0.0))
    seed = int(case["seed"])
    duration_s = float(case.get("duration_s", 760.0))
    onset_s = float(case.get("onset_s", 200.0))
    rng = np.random.default_rng([seed, 0xDEAD])

    t_s = np.arange(0.0, duration_s, 1.0)
    n = t_s.size
    t_us = (T_BASE_US + np.round(t_s * 1e6)).astype(np.int64)
    dt = t_s - onset_s
    sat = np.where(dt > 0, 1.0 - np.exp(-np.clip(dt, 0, None) / 80.0), 0.0)

    twin = {nd: 20.0 + 4.0 * np.sin(2 * np.pi * t_s / 5400.0 + i) for i, nd in enumerate(NODES)}
    res_t = {nd: _ar1_noise(rng, n, 0.72, 0.08) for nd in NODES}
    probe_off = {nd: np.zeros(n) for nd in NODES}
    cmd = {g: np.full(n, w) for g, w in COMMANDED.items()}
    res_p = {g: _ar1_noise(rng, n, 0.55, 0.015) for g in COMMANDED}
    plaus_extra: list[tuple[float, str, str]] = []

    if fault == "harness_short":
        # Short drops measured rail below commanded, cools downstream avionics, and spikes range check.
        sat_hs = np.where(dt > 0, 1.0 - np.exp(-np.clip(dt, 0, None) / 90.0), 0.0)
        res_p[target] -= np.where(dt >= 0, mag, 0.0)
        res_t["mcu"] -= 3.0 * sat_hs
        plaus_extra.append((onset_s + 15.0, "PLAUS_RANGE", "thermal.radio"))
    elif fault == "thermal_blanket_tear":
        # Localized MLI tear: steep cooling on panel, contradictory negative power & range spike.
        res_t[target] -= mag * sat
        res_t["structure"] -= 0.15 * mag * sat
        res_p["bus_5v"] -= np.where(dt >= 0, 1.1, 0.0)
        plaus_extra.append((onset_s + 20.0, "PLAUS_RANGE", f"thermal.{target}"))
    elif fault == "adc_ref_drift":
        # Shared ADC reference shift corrupts ALL probes AND power rail simultaneously,
        # while the independent IR array stays near truth (disagrees with probes).
        sign = 1.0 if mag >= 0 else -1.0
        rate = abs(mag)
        for nd in NODES:
            probe_off[nd] += np.where(dt > 0, sign * rate * dt, 0.0)
        res_p[target] += np.where(dt > 0, sign * 0.02 * dt, 0.0)
    else:
        raise ValueError(f"unsupported custom unknown fault {fault!r}")

    ctx: list[Envelope] = []
    seq: dict[str, int] = {}

    def env(src: str, t: int, payload: Any, kind: SourceKind = SourceKind.SIM) -> Envelope:
        seq[src] = seq.get(src, 0) + 1
        return Envelope(source_id=src, kind=kind, seq=seq[src], t_aligned_us=int(t), payload=payload)

    for g, w in COMMANDED.items():
        ctx.append(env("onboard.supervisor", int(t_us[0]), LoadCommand(group=g, power_w=w)))

    residual_series: dict[str, tuple[np.ndarray, np.ndarray, float]] = {}
    ir_nodes = ("fpga", "mcu", "battery", "regulator", "panel_px", "panel_pz")
    for nd in NODES:
        meas = twin[nd] + res_t[nd] + probe_off[nd] + rng.normal(0.0, SIGMA_T, n)
        ir = twin[nd] + res_t[nd] + rng.normal(0.0, SIGMA_IR, n)
        res = meas - twin[nd]
        residual_series[f"thermal.{nd}"] = (res, np.ones(n, dtype=bool), SIGMA_T)
        band = 1.645 * SIGMA_T
        for i in range(n):
            ctx.append(env(f"probe_{nd}", int(t_us[i]), ThermalReading(node=nd, temp_c=float(meas[i]))))
            ctx.append(env("twin", int(t_us[i]), Residual(f"thermal.{nd}", float(res[i]), SIGMA_T,
                                                          float(res[i] / SIGMA_T)), SourceKind.GROUND))
            ctx.append(env("twin", int(t_us[i]), TwinPrediction(nd, float(twin[nd][i]),
                                                                float(twin[nd][i] - band),
                                                                float(twin[nd][i] + band)), SourceKind.GROUND))
            if nd in ir_nodes and i % 5 == 0:
                ctx.append(env("ir_array", int(t_us[i]), ThermalReading(node=nd, temp_c=float(ir[i]))))
    for g in COMMANDED:
        meas_p = cmd[g] + res_p[g] + rng.normal(0.0, SIGMA_P, n)
        res = meas_p - cmd[g]
        residual_series[f"power.{g}"] = (res, np.ones(n, dtype=bool), SIGMA_P)
        v = 5.0 if g != "bus_3v3" else 3.3
        for i in range(n):
            ctx.append(env(f"ina_{g}", int(t_us[i]), PowerReading(g, v, float(meas_p[i] / v), float(meas_p[i]))))
            ctx.append(env("twin", int(t_us[i]), Residual(f"power.{g}", float(res[i]), SIGMA_P,
                                                          float(res[i] / SIGMA_P)), SourceKind.GROUND))

    events: list[Envelope] = []
    onset_us_c = int(T_BASE_US + round(onset_s * 1e6))
    for ch, (res, valid, sigma) in sorted(residual_series.items()):
        pre_mask = (t_us < onset_us_c) & valid
        if int(np.sum(pre_mask)) >= 30:
            mu, phi, sig_e = Whitener.fit(res[pre_mask], center=True, min_sigma=1e-9)
            w = Whitener(warmup=int(np.sum(pre_mask)), center=True, sigma_inflation=1.08)
            w.set_model(mu, phi, sig_e, prev=float(res[pre_mask][-1]))
            z_det = np.zeros_like(res)
            for i in range(res.size):
                if pre_mask[i] or not valid[i]:
                    continue
                zi = w.update(float(res[i]))
                z_det[i] = 0.0 if zi is None else zi
        else:
            z_det = res / sigma
        events.extend(_cusum_events(ch, t_us, z_det, valid, env, h=12.65))
    for ts_, code, ch in plaus_extra:
        i = min(int(np.searchsorted(t_s, ts_)), n - 1)
        events.append(env("anomaly", int(t_us[i]), Event(
            code=code, severity=Severity.LOW, subsystem=ch.split(".", 1)[0], channel=ch,
            message=f"{code} on {ch}", level="L0",
            data={"stat": 1.0, "threshold": 1.0, "direction": "", "first_t_us": int(t_us[i])}),
            SourceKind.GROUND))
    events.sort(key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
    if events:
        t_open = events[0].t_aligned_us
        events.insert(0, env("correlator", t_open, Event(
            code="INCIDENT_OPEN", severity=Severity.MEDIUM, subsystem="ground",
            channel=events[0].payload.channel, message=f"OPEN {case['id']}",
            data={"incident_id": str(case["id"])}), SourceKind.GROUND))
    ctx.append(env("supervisor", int(t_us[0]), ModeChange(Mode.BOOT, Mode.NOMINAL, "boot ok")))
    ctx.append(env("fault_lab", int(T_BASE_US + onset_s * 1e6), Event(
        code="FAULT_INJECTED", severity=Severity.INFO, subsystem="sim", channel=target,
        message=f"inject {fault}", data=sp)))
    ctx.sort(key=lambda e: (e.t_aligned_us, e.source_id, e.seq))

    truth = [{"fault": fault, "target": target, "magnitude": mag}]
    meta = {**meta_base, "incident_id": str(case["id"]), "recording": f"held_out:{case['id']}",
            "ground_truth": truth, "reveal": True}
    return events, ctx, meta, truth


def _run_synth_case(case: Mapping[str, Any], autopsy: Autopsy,
                    meta_base: Mapping[str, Any]) -> tuple[IncidentReport, list[str]]:
    faults = [dict(f) for f in case["faults"]]
    custom = any(f["fault"] in CUSTOM_UNKNOWN_FAULTS for f in faults)
    if custom:
        events, ctx, meta, truth = _make_custom_unknown(case, meta_base)
    else:
        onset_s = float(case.get("onset_s", 200.0))
        inc = make_incident(
            faults,
            seed=int(case["seed"]),
            duration_s=float(case.get("duration_s", 760.0)),
            onset_s=onset_s,
            incident_id=str(case["id"]),
            reveal=True,
        )
        stuck_nodes = frozenset(
            str(f.get("target", "")) for f in faults if f.get("fault") == "sensor_stuck"
        )
        events, ctx = _add_coloured_perturbation(
            inc.events, inc.context, int(case["seed"]),
            stuck_nodes=stuck_nodes, onset_us=int(T_BASE_US + round(onset_s * 1e6)),
        )
        meta = {**inc.meta, **meta_base, "recording": f"held_out:{case['id']}"}
        truth = inc.truth
    rep = autopsy.build(events, ctx, meta)
    return rep, [str(g["fault"]) for g in truth]


def _empty_unknown_report(case_id: str, meta_base: Mapping[str, Any]) -> dict[str, Any]:
    return {"incident_id": case_id, "hypotheses": [{"fault": UNKNOWN, "prob": 1.0}],
            "config_hash": meta_base["config_hash"], "git_sha": meta_base["git_sha"]}


def evaluate_held_out(held_out_dir: str | Path = HELD_OUT_DIR, *,
                      include_pipeline: bool = True,
                      suites: Sequence[str] | None = None) -> AutopsyEvalResult:
    """Run held-out autopsy evaluation suites and return structured scoring metrics."""
    directory = Path(held_out_dir)
    autopsy = Autopsy()
    lib = autopsy.lib
    cfg_h = config_hash(list(AUTOPSY_CONFIG_FILES))
    cfg_files = [str(p.relative_to(REPO_ROOT)) for p in AUTOPSY_CONFIG_FILES]
    sha = git_sha()
    meta_base = {"config_hash": cfg_h, "git_sha": sha}

    all_reports: list[IncidentReport | Mapping[str, Any]] = []
    all_truths: list[list[str]] = []
    suite_buckets: dict[str, tuple[list[Any], list[list[str]]]] = {}
    tier_buckets: dict[str, tuple[list[Any], list[list[str]]]] = {}
    case_rows: list[dict[str, Any]] = []

    for suite_data in _load_suites(directory):
        sname = str(suite_data.get("suite", Path(suite_data["_path"]).stem))
        source = str(suite_data.get("source", "synthetic"))
        if suites is not None and sname not in suites:
            continue
        if source == "pipeline" and not include_pipeline:
            continue
        suite_buckets.setdefault(sname, ([], []))

        for case in suite_data.get("cases", []):
            cid = str(case["id"])
            tier = str(case.get("tier", "nominal"))
            tier_buckets.setdefault(tier, ([], []))

            if source == "pipeline":
                rep_obj, truth_labels = _run_pipeline_case(case, meta_base)
                detected = rep_obj is not None
                rep_for_score: Any = rep_obj if rep_obj is not None else _empty_unknown_report(cid, meta_base)
                ranked = [(h.fault, float(h.prob)) for h in rep_obj.hypotheses] if rep_obj else [(UNKNOWN, 1.0)]
            else:
                rep_obj, truth_labels = _run_synth_case(case, autopsy, meta_base)
                detected = True
                rep_for_score = rep_obj
                ranked = [(h.fault, float(h.prob)) for h in rep_obj.hypotheses]

            canon_truth = sorted({lib.canonical(lb) for lb in truth_labels})
            top1_label, top1_prob = ranked[0] if ranked else (UNKNOWN, 1.0)
            top3_labels = [k for k, _ in ranked[:3]]
            hit1 = top1_label in canon_truth
            hit3 = all(t in top3_labels for t in canon_truth)

            all_reports.append(rep_for_score)
            all_truths.append(truth_labels)
            suite_buckets[sname][0].append(rep_for_score)
            suite_buckets[sname][1].append(truth_labels)
            tier_buckets[tier][0].append(rep_for_score)
            tier_buckets[tier][1].append(truth_labels)
            case_rows.append({
                "id": cid,
                "suite": sname,
                "source": source,
                "tier": tier,
                "detected": detected,
                "truth": canon_truth,
                "truth_raw": truth_labels,
                "top1": top1_label,
                "top1_prob": round(top1_prob, 4),
                "top3": [[k, round(p, 4)] for k, p in ranked[:3]],
                "top1_hit": hit1,
                "top3_hit": hit3,
                "n_components": len(rep_obj.components) if rep_obj is not None else 0,
            })

    overall = score(all_reports, all_truths, library=lib)
    by_suite = {k: score(rs, gts, library=lib) for k, (rs, gts) in sorted(suite_buckets.items())}
    by_tier = {k: score(rs, gts, library=lib) for k, (rs, gts) in sorted(tier_buckets.items())}
    return AutopsyEvalResult(
        overall=overall,
        by_suite=by_suite,
        by_tier=by_tier,
        cases=case_rows,
        config_hash=cfg_h,
        config_files=cfg_files,
        git_sha=sha,
        library_hash=lib.sha256,
        twin_overrides=dict(PIPELINE_TWIN_OVERRIDES),
        perturbation_spec=dict(PERTURBATION_SPEC),
    )
