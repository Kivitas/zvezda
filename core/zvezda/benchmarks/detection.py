"""Detection benchmark suite (plan.md §13, plan-critique.md #3 & #4).

Measures early fault detection against operational red limits (``limit_c`` in
``config/thermal/spacecraft.yaml``) over N >= 30 seeded, randomized fault injections
run through the real ``Plant`` + ``TwinStage`` + ``AnomalyStage`` stack:

* **Detection lead time** ``t_limit_cross - t_detect`` (full distribution: min, p10,
  median, mean, p90, max; per-trial records; counterfactual limit crossing without
  supervisor load-shedding, matching plan.md §8.1 "naive limit alarm would have fired at").
* **Missed detection rate** above the stated per-class detection floors.
* **Detection channel share** (% first raised by ``power`` vs ``thermal`` vs ``other``),
  never crediting the thermal twin for what the power monitor caught first.
* **False alarm rate** on >= 10 h simulated clean runs using the exact one-sided
  Poisson 95 % upper bound (``zvezda.anomaly.metrics.false_alarm_rate``), with an
  explicit note that >= 10 h clean runs on real physical hardware remain pending.
* **Delay-vs-FAR curve (AMOC)** via ``zvezda.anomaly.metrics.delay_far_curve`` sweeping
  CUSUM ``h`` on AR(1)-prewhitened thermal residuals, rendered as a standalone
  dark-themed SVG plot.
"""
from __future__ import annotations

import copy
import html
import math
from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
import yaml
from scipy.stats import trim_mean

from zvezda.anomaly import (
    DEFAULT_PLAUSIBILITY,
    SHORT_WARMUP_PRESET,
    AnomalyStage,
    delay_far_curve,
    false_alarm_rate,
)
from zvezda.anomaly.metrics import CurvePoint
from zvezda.anomaly.whitening import PeriodicBaseline, Whitener
from zvezda.messages import Event, Severity
from zvezda.pipeline import IR_SOURCE, TRUTH_SOURCE, residual_config, subsystem_map
from zvezda.record import config_hash, git_sha
from zvezda.sim.plant import PLANT_YAML, REPO_ROOT, SPACECRAFT_YAML, Plant
from zvezda.twin import TwinStage, base_channel, short_source

#: Sub-second offsets per 1 s hitting every Plant sensor cadence (.0 probe, .2/.7 power, .5 IR on even s).
_SUBSTEP_EVEN_US = (0, 200_000, 500_000, 700_000)
_SUBSTEP_ODD_US = (0, 200_000, 700_000)

#: Configuration files covered by ``DetectionBenchmarkResult.config_hash``.
DETECTION_CONFIG_FILES = (SPACECRAFT_YAML, PLANT_YAML)

#: Stated detection floors per fault class (plan.md §13).
DETECTION_FLOORS: dict[str, dict[str, Any]] = {
    "parasitic_load": {
        "floor": 0.25,
        "unit": "W",
        "note": "power residual sigma=0.01 W (1 s bin); thermal rise secondary",
    },
    "heatsink_degraded": {
        "floor": 1.5,
        "unit": "x resistance",
        "note": "33 % conductance loss (G/1.5; ~+2.5 C steady-state delta-T on payload)",
    },
    "regulator_efficiency_drop": {
        "floor": 0.05,
        "unit": "eta drop",
        "note": "~+0.32 W extra loss at nominal 4.3 W load (eta 0.85 -> 0.80)",
    },
}

#: Default CUSUM threshold sweep for the AMOC curve (k = 0.5, 1 s prewhitened residuals).
DEFAULT_H_VALUES: tuple[float, ...] = (2.5, 3.5, 4.5, 6.0, 8.0, 10.0, 12.65, 16.0, 20.0)


def _load_plant_cfg() -> dict[str, Any]:
    with open(PLANT_YAML, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _make_anomaly_stage(twin: TwinStage, preset: dict[str, Any] | None) -> AnomalyStage:
    """Construct AnomalyStage identically to ``GroundSegment`` (incl. per-channel plausibility)."""
    net, power = twin.net, twin.power
    plaus: dict[str, Any] = {}
    for n in net.nodes:
        plaus[f"thermal.{n.id}"] = DEFAULT_PLAUSIBILITY["thermal"]
        plaus[f"thermal.{n.id}@{short_source(IR_SOURCE)}"] = DEFAULT_PLAUSIBILITY["thermal"]
    for g in power.groups:
        plaus[f"power.{g}"] = DEFAULT_PLAUSIBILITY["power"]
    return AnomalyStage(
        residual_config=residual_config(net, power, preset),
        plausibility_config=plaus,
        subsystem_map=subsystem_map(net, power),
    )


def _summarize_detector_preset(twin: TwinStage, anom: AnomalyStage, label: str) -> dict[str, Any]:
    """Extract effective ResidualChannelConfig parameters per channel class from code."""
    net, power = twin.net, twin.power
    interior_node = next(n.id for n in net.nodes if n.area_m2 == 0)
    exterior_node = next((n.id for n in net.nodes if n.area_m2 > 0), interior_node)
    power_grp = next(iter(power.groups))

    def _row(ch: str) -> dict[str, Any]:
        c = anom.config_for(ch)
        eff_warmup_s = max(c.warmup * c.period_s, c.baseline_period_s + c.baseline_settle_s)
        return {
            "channel_example": ch,
            "warmup_s": round(eff_warmup_s, 1),
            "whitener_sigma_inflation": float(c.whitener_sigma_inflation),
            "mean_track_s": float(c.mean_track_s),
            "periodic_baseline": c.baseline_period_s > 0,
            "baseline_period_s": float(c.baseline_period_s),
            "baseline_settle_s": float(c.baseline_settle_s),
            "baseline_harmonics": int(c.baseline_harmonics),
            "cusum_arl0_s": float(c.cusum_arl0_s),
            "ewma_lambda": float(c.ewma_lambda),
        }

    return {
        "preset": label,
        "power": _row(f"power.{power_grp}"),
        "thermal_interior": _row(f"thermal.{interior_node}"),
        "thermal_exterior": _row(f"thermal.{exterior_node}"),
    }


@dataclass(frozen=True)
class TrialSpec:
    """One deterministic fault-injection trial configuration."""

    trial_id: int
    seed: int
    fault: str
    target: str
    magnitude: float
    onset_s: float
    phase0_s: float
    tier: str
    above_floor: bool
    below_floor: bool = False


@dataclass
class DetectionBenchmarkResult:
    """Complete output of :func:`run_detection_benchmark`."""

    seed: int
    n_trials: int
    lead_time_stats_s: dict[str, float | int | None]
    thermal_first_lead_stats_s: dict[str, float | int | None]
    power_first_lead_stats_s: dict[str, float | int | None]
    missed_detection: dict[str, Any]
    channel_share: dict[str, float]
    clean_far_sim: dict[str, Any]
    amoc_curve: list[dict[str, Any]]
    amoc_config: dict[str, Any]
    trial_detector_config: dict[str, Any]
    detection_floors: dict[str, dict[str, Any]]
    trials: list[dict[str, Any]]
    config_hash: str
    config_files: list[str]
    git_sha: str
    honest_framing: list[str]

    def to_dict(self) -> dict[str, Any]:
        """JSON-serialisable dictionary (converts inf/nan to ``None`` for strict JSON)."""
        return _json_clean({
            "seed": self.seed,
            "n_trials": self.n_trials,
            "lead_time_stats_s": self.lead_time_stats_s,
            "thermal_first_lead_stats_s": self.thermal_first_lead_stats_s,
            "power_first_lead_stats_s": self.power_first_lead_stats_s,
            "missed_detection": self.missed_detection,
            "channel_share": self.channel_share,
            "clean_far_sim": self.clean_far_sim,
            "amoc_curve": self.amoc_curve,
            "amoc_config": self.amoc_config,
            "trial_detector_config": self.trial_detector_config,
            "detection_floors": self.detection_floors,
            "trials": self.trials,
            "config_hash": self.config_hash,
            "config_files": self.config_files,
            "git_sha": self.git_sha,
            "honest_framing": self.honest_framing,
        })


def _json_clean(obj: Any) -> Any:
    if isinstance(obj, float):
        return None if not math.isfinite(obj) else round(obj, 4)
    if isinstance(obj, dict):
        return {k: _json_clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [_json_clean(v) for v in obj]
    return obj


def _dist_stats(values: Sequence[float]) -> dict[str, float | int | None]:
    finite = [float(v) for v in values if math.isfinite(v)]
    if not finite:
        return {"n": 0, "min": None, "p10": None, "median": None, "mean": None, "p90": None, "max": None}
    arr = np.asarray(finite, dtype=float)
    return {
        "n": int(arr.size),
        "min": float(np.min(arr)),
        "p10": float(np.percentile(arr, 10)),
        "median": float(np.median(arr)),
        "mean": float(np.mean(arr)),
        "p90": float(np.percentile(arr, 90)),
        "max": float(np.max(arr)),
    }


def build_trial_specs(n_trials: int = 42, seed: int = 2026, warmup_s: float = 360.0) -> list[TrialSpec]:
    """Generate deterministic, randomized fault-injection trials across classes and orbit phases.

    Covers:
    * ``parasitic_load`` (power-visible; ``payload``, ``bus_5v``, and ``bus_3v3`` targets)
    * ``heatsink_degraded`` (thermal-only; ``regulator`` and ``radio`` cross red limits;
      ``payload`` and ``fpga`` are radiatively coupled to ``panel_pz`` and remain below limit)
    * ``regulator_efficiency_drop`` (thermal-only; power reading unchanged)

    For ``n_trials >= 18``, includes 6 ``below_floor`` trials (2 per class) to empirically
    bracket the stated ``DETECTION_FLOORS`` while computing the §13 missed-detection rate on
    ``above_floor`` trials only.
    """
    if n_trials < 1:
        raise ValueError("n_trials must be >= 1")
    rng = np.random.default_rng(seed)
    period_s = 5400.0
    specs: list[TrialSpec] = []

    if n_trials == 1:
        n_para, n_hs, n_reg = 1, 0, 0
    elif n_trials == 2:
        n_para, n_hs, n_reg = 1, 1, 0
    else:
        n_para = max(1, round(n_trials * (14 / 42)))
        n_reg = max(1, round(n_trials * (12 / 42)))
        n_hs = n_trials - n_para - n_reg
        while n_hs < 1:
            if n_para >= n_reg and n_para > 1:
                n_para -= 1
            elif n_reg > 1:
                n_reg -= 1
            n_hs = n_trials - n_para - n_reg

    include_below = n_trials >= 18
    n_bf_para = 2 if include_below and n_para >= 6 else 0
    n_bf_hs = 2 if include_below and n_hs >= 6 else 0
    n_bf_reg = 2 if include_below and n_reg >= 6 else 0

    bf_para_mags = (0.004, 0.012)
    bf_hs_mags = (1.04, 1.12)
    bf_reg_mags = (0.004, 0.012)

    tid = 0
    para_targets = ("payload", "bus_5v", "payload", "bus_5v", "bus_3v3")
    for i in range(n_para):
        if i < n_bf_para:
            target = "payload" if i % 2 == 0 else "bus_5v"
            mag = bf_para_mags[i % len(bf_para_mags)]
            tier = "below_floor"
            below = True
        else:
            j = i - n_bf_para
            above_n = n_para - n_bf_para
            target = para_targets[j % len(para_targets)]
            if j < max(1, above_n // 4):
                target = "payload" if j % 2 == 0 else "bus_5v"
                mag = float(rng.uniform(0.35, 1.5))
                tier = "near_floor"
            elif target == "payload":
                mag = float(rng.uniform(8.5, 16.0))
                tier = "limit_crossing"
            elif target == "bus_5v":
                mag = float(rng.uniform(22.0, 36.0))
                tier = "limit_crossing"
            else:
                mag = float(rng.uniform(28.0, 38.0))
                tier = "limit_crossing"
            below = False
        above = mag >= DETECTION_FLOORS["parasitic_load"]["floor"]
        specs.append(TrialSpec(
            trial_id=tid, seed=seed * 100 + tid, fault="parasitic_load", target=target,
            magnitude=round(mag, 3), onset_s=round(float(rng.uniform(warmup_s + 20.0, warmup_s + 140.0)), 1),
            phase0_s=round(float(rng.uniform(0.0, period_s)), 1), tier=tier, above_floor=above,
            below_floor=below,
        ))
        tid += 1

    # Mix regulator and radio (both cross red limits under degraded conduction) with payload/fpga (non-limit).
    hs_targets = ("regulator", "radio", "payload", "regulator", "radio", "fpga")
    for i in range(n_hs):
        if i < n_bf_hs:
            target = "payload" if i % 2 == 0 else "regulator"
            mag = bf_hs_mags[i % len(bf_hs_mags)]
            tier = "below_floor"
            below = True
        else:
            j = i - n_bf_hs
            above_n = n_hs - n_bf_hs
            if j < max(1, above_n // 6):
                target = "payload"
                mag = float(rng.uniform(1.6, 2.8))
                tier = "near_floor"
            else:
                target = hs_targets[j % len(hs_targets)]
                if target == "regulator":
                    mag = float(rng.uniform(16.0, 36.0))
                    tier = "limit_crossing"
                elif target == "radio":
                    mag = float(rng.uniform(28.0, 40.0))
                    tier = "limit_crossing"
                elif target == "payload":
                    mag = float(rng.uniform(9.0, 22.0))
                    tier = "non_limit"
                else:
                    mag = float(rng.uniform(18.0, 34.0))
                    tier = "non_limit"
            below = False
        above = mag >= DETECTION_FLOORS["heatsink_degraded"]["floor"]
        specs.append(TrialSpec(
            trial_id=tid, seed=seed * 100 + tid, fault="heatsink_degraded", target=target,
            magnitude=round(mag, 3), onset_s=round(float(rng.uniform(warmup_s + 20.0, warmup_s + 140.0)), 1),
            phase0_s=round(float(rng.uniform(0.0, period_s)), 1), tier=tier, above_floor=above,
            below_floor=below,
        ))
        tid += 1

    for i in range(n_reg):
        if i < n_bf_reg:
            mag = bf_reg_mags[i % len(bf_reg_mags)]
            tier = "below_floor"
            below = True
        else:
            j = i - n_bf_reg
            above_n = n_reg - n_bf_reg
            if j < max(1, above_n // 5):
                mag = float(rng.uniform(0.06, 0.16))
                tier = "near_floor"
            else:
                mag = float(rng.uniform(0.50, 0.68))
                tier = "limit_crossing"
            below = False
        above = mag >= DETECTION_FLOORS["regulator_efficiency_drop"]["floor"]
        specs.append(TrialSpec(
            trial_id=tid, seed=seed * 100 + tid, fault="regulator_efficiency_drop", target="regulator",
            magnitude=round(mag, 4), onset_s=round(float(rng.uniform(warmup_s + 20.0, warmup_s + 140.0)), 1),
            phase0_s=round(float(rng.uniform(0.0, period_s)), 1), tier=tier, above_floor=above,
            below_floor=below,
        ))
        tid += 1

    return specs


def _channel_class(channel: str) -> str:
    if channel.startswith("power."):
        return "power"
    if channel.startswith("thermal."):
        return "thermal"
    return "other"


def _relevant_channels(spec: TrialSpec, power_model: Any) -> set[str]:
    """Base channel names physically affected by ``spec`` (prevents crediting off-target false alarms)."""
    if spec.fault == "parasitic_load":
        grp = power_model.groups.get(spec.target)
        chans = {f"power.{spec.target}"}
        if grp is not None:
            chans.update(f"thermal.{nd}" for nd in grp.nodes)
        return chans
    return {f"thermal.{spec.target}"}


def _init_plant_once(seed: int, phase0_s: float, base_pcfg: dict[str, Any]) -> Plant:
    """Create ``Plant`` with randomized ``phase0_s`` while running ``_spin_up()`` only once."""
    orig_spin_up = dict(base_pcfg.get("spin_up") or {})
    fast_cfg = copy.deepcopy(base_pcfg)
    fast_cfg["spin_up"] = {**orig_spin_up, "orbits": 0.0}
    plant = Plant(seed, SPACECRAFT_YAML, plant_config=fast_cfg)
    if hasattr(plant.env, "phase0_s"):
        plant.env.phase0_s = phase0_s
    plant.pcfg["spin_up"] = orig_spin_up
    plant.x = plant._spin_up()
    return plant


def _run_trial(
    spec: TrialSpec,
    base_pcfg: dict[str, Any],
    detect_window_s: float = 900.0,
    limit_horizon_s: float = 3600.0,
) -> dict[str, Any]:
    """Run one randomized fault injection through Plant + TwinStage + AnomalyStage."""
    plant = _init_plant_once(spec.seed, spec.phase0_s, base_pcfg)
    twin = TwinStage.from_yaml(
        SPACECRAFT_YAML, step_s=1.0, decimation=1, ensemble=0, assim_gain_per_s=1.0 / 3600.0,
    )
    if hasattr(twin.env, "phase0_s"):
        twin.env.phase0_s = spec.phase0_s
    anom = _make_anomaly_stage(twin, SHORT_WARMUP_PRESET)
    relevant = _relevant_channels(spec, twin.power)

    onset_s = round(spec.onset_s)
    onset_us = onset_s * 1_000_000
    detect_end_s = onset_s + round(detect_window_s)

    first_det_us: int | None = None
    first_det_ch: str | None = None
    first_det_code: str | None = None
    first_thermal_us: int | None = None
    first_power_us: int | None = None
    target_events: list[dict[str, Any]] = []
    off_target_events: list[dict[str, Any]] = []

    def _record_event(t_us: int, ev: Event) -> None:
        nonlocal first_det_us, first_det_ch, first_det_code, first_thermal_us, first_power_us
        if t_us < onset_us or not ev.code.startswith("ANOM_"):
            return
        ch = ev.channel
        bch = base_channel(ch)
        entry = {"t_s": round((t_us - onset_us) / 1e6, 2), "channel": ch, "code": ev.code}
        if bch not in relevant:
            off_target_events.append(entry)
            return
        target_events.append(entry)
        cls = _channel_class(ch)
        if first_det_us is None:
            first_det_us, first_det_ch, first_det_code = t_us, ch, ev.code
        if cls == "thermal" and first_thermal_us is None:
            first_thermal_us = t_us
        if cls == "power" and first_power_us is None:
            first_power_us = t_us

    for sec in range(detect_end_s + 1):
        offsets = _SUBSTEP_EVEN_US if sec % 2 == 0 else _SUBSTEP_ODD_US
        for off in offsets:
            t_us = sec * 1_000_000 + off
            if t_us == onset_us:
                plant.on_event(t_us, Event(
                    code="FAULT_INJECTED", severity=Severity.INFO, subsystem="sim",
                    channel=spec.target, message=f"inject {spec.fault}",
                    data={"fault": spec.fault, "target": spec.target, "magnitude": spec.magnitude},
                ))
            for e in plant.step(t_us):
                if e.source_id == TRUTH_SOURCE:
                    continue
                for tw in twin.process(e):
                    for ev in anom.process(tw):
                        _record_event(t_us, ev.payload)
                for ev in anom.process(e):
                    _record_event(t_us, ev.payload)
        if first_det_us is not None:
            # Early exit once a target-relevant alarm fires (on parasitic_load, power fires first;
            # first_thermal_delay_s therefore stays None = "not waited for", not "undetected").
            break

    # Counterfactual operational red-limit crossing (plan.md §8.1: no supervisor load-shedding).
    limit_end_us = onset_us + round(limit_horizon_s * 1e6)
    cur_us = plant.t_us
    if cur_us < onset_us:
        plant.on_event(onset_us, Event(
            code="FAULT_INJECTED", severity=Severity.INFO, subsystem="sim",
            channel=spec.target, message=f"inject {spec.fault}",
            data={"fault": spec.fault, "target": spec.target, "magnitude": spec.magnitude},
        ))
    while not any(t >= onset_us for t, _, _ in plant.limit_crossings) and cur_us < limit_end_us:
        cur_us += 1_000_000
        plant.step(cur_us)

    crossings = [(t, n, T) for t, n, T in plant.limit_crossings if t >= onset_us]
    if crossings:
        cross_us, cross_node, cross_temp = min(crossings, key=lambda x: x[0])
        cross_s: float | None = (cross_us - onset_us) / 1e6
    else:
        cross_us, cross_node, cross_temp, cross_s = None, None, None, None

    det_delay_s = None if first_det_us is None else (first_det_us - onset_us) / 1e6
    if first_det_us is None:
        lead_s: float | None = None
    elif cross_us is None:
        lead_s = math.inf
    else:
        lead_s = (cross_us - first_det_us) / 1e6

    detected_before_limit = (
        first_det_us is not None if cross_us is None else first_det_us < cross_us
    )
    first_cls = _channel_class(first_det_ch) if first_det_ch else None
    actual_tier = (
        "below_floor" if spec.below_floor
        else ("limit_crossing" if cross_s is not None else "non_limit")
    )
    thermal_waited = first_cls is None or first_cls == "thermal"

    return {
        "trial_id": spec.trial_id,
        "seed": spec.seed,
        "fault": spec.fault,
        "target": spec.target,
        "magnitude": spec.magnitude,
        "planned_tier": spec.tier,
        "tier": actual_tier,
        "above_floor": spec.above_floor,
        "below_floor": spec.below_floor,
        "onset_s": spec.onset_s,
        "phase0_s": spec.phase0_s,
        "detect_delay_s": det_delay_s,
        "detect_channel": first_det_ch,
        "detect_class": first_cls,
        "detect_code": first_det_code,
        "thermal_waited": thermal_waited,
        "first_thermal_delay_s": None if first_thermal_us is None else (first_thermal_us - onset_us) / 1e6,
        "first_power_delay_s": None if first_power_us is None else (first_power_us - onset_us) / 1e6,
        "target_channel_event_count": len(target_events),
        "target_channel_events": target_events[:5],
        "off_target_false_alarms": off_target_events[:10],
        "limit_cross_s": cross_s,
        "limit_cross_node": cross_node,
        "limit_c": None if cross_node is None else plant.limits[cross_node],
        "limit_cross_temp_c": None if cross_temp is None else round(cross_temp, 2),
        "lead_time_s": lead_s,
        "detected_before_limit": detected_before_limit,
    }


def _fit_whitener_model(
    t_fit: np.ndarray,
    x_fit: np.ndarray,
    cfg: Any,
) -> tuple[PeriodicBaseline | None, Whitener]:
    """Fit public ``PeriodicBaseline`` (when configured) and ``Whitener`` with matching inflation."""
    if cfg.baseline_period_s > 0:
        bl = PeriodicBaseline(
            cfg.baseline_period_s,
            cfg.baseline_harmonics,
            drift_order=cfg.baseline_drift_order,
        )
        bl.fit(t_fit, x_fit)
        de = x_fit - np.array([bl(float(t)) for t in t_fit]) - bl.drift(t_fit - t_fit[-1])
        mu, phi, sig = Whitener.fit(de, center=cfg.whitener_center, min_sigma=1e-9)
        if cfg.whitener_center:
            tail = t_fit > t_fit[-1] - 600.0
            if int(np.sum(tail)) >= 10:
                local = x_fit[tail] - np.array([bl(float(t)) for t in t_fit[tail]])
                mu = float(trim_mean(local, 0.1))
        w = Whitener(
            warmup=max(10, int(de.size)),
            center=cfg.whitener_center,
            sigma_inflation=cfg.whitener_sigma_inflation,
        )
        w.set_model(mu, phi, sig, prev=float(de[-1]))
        return bl, w

    mu, phi, sig = Whitener.fit(x_fit, center=cfg.whitener_center, min_sigma=1e-9)
    w = Whitener(
        warmup=max(10, int(x_fit.size)),
        center=cfg.whitener_center,
        sigma_inflation=cfg.whitener_sigma_inflation,
    )
    w.set_model(mu, phi, sig, prev=float(x_fit[-1]))
    return None, w


def _apply_whitener(
    t_s: np.ndarray,
    x: np.ndarray,
    bl: PeriodicBaseline | None,
    w_template: Whitener,
) -> np.ndarray:
    """Apply baseline subtraction (if configured) and a frozen whitener copy to a residual trace."""
    w = copy.deepcopy(w_template)
    vals = x if bl is None else x - np.array([bl(float(t)) for t in t_s])
    out = [w.update(float(v)) for v in vals]
    return np.asarray([0.0 if z is None else z for z in out], dtype=float)


def run_clean_far_sim(
    duration_h: float = 10.0,
    seed: int = 7,
    use_short_warmup: bool = False,
    amoc_fault_specs: Sequence[TrialSpec] = (),
) -> tuple[dict[str, Any], list[np.ndarray], list[tuple[np.ndarray, int]], dict[str, Any]]:
    """Run an accelerated clean SIM orbit run and produce matched AMOC traces for all 12 thermal nodes.

    Fits public :class:`PeriodicBaseline` (when ``use_short_warmup=False``) and
    :class:`Whitener` (with each channel's exact ``whitener_sigma_inflation``) over the warm-up
    window without accessing private ``AnomalyStage`` attributes. Fault traces for the AMOC curve
    branch from a clean post-warmup snapshot of the exact same ``(Plant, TwinStage)`` so clean
    and fault traces undergo identical baseline subtraction and AR(1) prewhitening.
    """
    plant = Plant(seed, SPACECRAFT_YAML)
    twin = TwinStage.from_yaml(
        SPACECRAFT_YAML, step_s=1.0, decimation=1, ensemble=0, assim_gain_per_s=1.0 / 3600.0,
    )
    preset = SHORT_WARMUP_PRESET if use_short_warmup else None
    preset_label = "SHORT_WARMUP_PRESET" if use_short_warmup else "production (PeriodicBaseline)"
    anom = _make_anomaly_stage(twin, preset)
    det_summary = _summarize_detector_preset(twin, anom, preset_label)
    warmup_s = 360 if use_short_warmup else 7200
    fit_start_s = 60 if use_short_warmup else 1800
    eval_s = round(duration_h * 3600.0)
    total_s = warmup_s + eval_s
    eval_start_us = warmup_s * 1_000_000

    thermal_nodes = tuple(n.id for n in twin.net.nodes)
    trace_chs = {f"thermal.{nd}" for nd in thermal_nodes}
    fit_t: dict[str, list[float]] = {ch: [] for ch in sorted(trace_chs)}
    fit_x: dict[str, list[float]] = {ch: [] for ch in sorted(trace_chs)}
    eval_t: dict[str, list[float]] = {ch: [] for ch in sorted(trace_chs)}
    eval_x: dict[str, list[float]] = {ch: [] for ch in sorted(trace_chs)}

    alarm_times_s: list[float] = []
    alarm_records: list[dict[str, Any]] = []
    snap_plant: Plant | None = None
    snap_twin: TwinStage | None = None

    for sec in range(total_s):
        if amoc_fault_specs and sec == warmup_s:
            snap_plant = copy.deepcopy(plant)
            snap_twin = copy.deepcopy(twin)
        offsets = _SUBSTEP_EVEN_US if sec % 2 == 0 else _SUBSTEP_ODD_US
        bin_sum: dict[str, float] = {}
        bin_n: dict[str, int] = {}
        for off in offsets:
            t_us = sec * 1_000_000 + off
            for e in plant.step(t_us):
                if e.source_id == TRUTH_SOURCE:
                    continue
                for tw in twin.process(e):
                    if tw.type == "residual" and tw.payload.channel in trace_chs:
                        ch = tw.payload.channel
                        bin_sum[ch] = bin_sum.get(ch, 0.0) + float(tw.payload.value)
                        bin_n[ch] = bin_n.get(ch, 0) + 1
                    for ev in anom.process(tw):
                        if t_us >= eval_start_us and ev.payload.code.startswith(("ANOM_", "PLAUS_")):
                            alarm_times_s.append((t_us - eval_start_us) / 1e6)
                            alarm_records.append({
                                "t_s": round((t_us - eval_start_us) / 1e6, 1),
                                "code": ev.payload.code,
                                "channel": ev.payload.channel,
                            })
                for ev in anom.process(e):
                    if t_us >= eval_start_us and ev.payload.code.startswith(("ANOM_", "PLAUS_")):
                        alarm_times_s.append((t_us - eval_start_us) / 1e6)
                        alarm_records.append({
                            "t_s": round((t_us - eval_start_us) / 1e6, 1),
                            "code": ev.payload.code,
                            "channel": ev.payload.channel,
                        })
        for ch, n_samp in bin_n.items():
            mean_val = bin_sum[ch] / n_samp
            if fit_start_s <= sec < warmup_s:
                fit_t[ch].append(float(sec))
                fit_x[ch].append(mean_val)
            elif sec >= warmup_s:
                eval_t[ch].append(float(sec))
                eval_x[ch].append(mean_val)

    models: dict[str, tuple[PeriodicBaseline | None, Whitener]] = {}
    clean_z_traces: list[np.ndarray] = []
    inflations: dict[str, float] = {}
    for nd in thermal_nodes:
        ch = f"thermal.{nd}"
        cfg = anom.config_for(ch)
        inflations[ch] = float(cfg.whitener_sigma_inflation)
        if len(fit_x[ch]) < 30 or len(eval_x[ch]) < 60:
            continue
        bl, w_tpl = _fit_whitener_model(np.asarray(fit_t[ch]), np.asarray(fit_x[ch]), cfg)
        models[ch] = (bl, w_tpl)
        z_eval = _apply_whitener(np.asarray(eval_t[ch]), np.asarray(eval_x[ch]), bl, w_tpl)
        clean_z_traces.append(z_eval)

    # Branch fault traces from the exact post-warmup clean snapshot so baseline + whitening match identically.
    fault_z_traces: list[tuple[np.ndarray, int]] = []
    pre_fault_s = 60
    post_fault_s = 360
    if snap_plant is not None and snap_twin is not None:
        for sp in amoc_fault_specs:
            ch = f"thermal.{sp.target}"
            if ch not in models:
                continue
            fp = copy.deepcopy(snap_plant)
            ft = copy.deepcopy(snap_twin)
            t_inj_us = (warmup_s + pre_fault_s) * 1_000_000
            ts_list: list[float] = []
            xs_list: list[float] = []
            for sec in range(warmup_s, warmup_s + pre_fault_s + post_fault_s):
                offsets = _SUBSTEP_EVEN_US if sec % 2 == 0 else _SUBSTEP_ODD_US
                b_sum = 0.0
                b_n = 0
                for off in offsets:
                    t_us = sec * 1_000_000 + off
                    if t_us == t_inj_us:
                        fp.on_event(t_us, Event(
                            code="FAULT_INJECTED", severity=Severity.INFO, subsystem="sim",
                            channel=sp.target, message=f"inject {sp.fault}",
                            data={"fault": sp.fault, "target": sp.target, "magnitude": sp.magnitude},
                        ))
                    for e in fp.step(t_us):
                        if e.source_id == TRUTH_SOURCE:
                            continue
                        for tw in ft.process(e):
                            if tw.type == "residual" and tw.payload.channel == ch:
                                b_sum += float(tw.payload.value)
                                b_n += 1
                if b_n > 0:
                    ts_list.append(float(sec))
                    xs_list.append(b_sum / b_n)
            if len(xs_list) > pre_fault_s + 30:
                bl, w_tpl = models[ch]
                z_fault = _apply_whitener(np.asarray(ts_list), np.asarray(xs_list), bl, w_tpl)
                fault_z_traces.append((z_fault, pre_fault_s))

    far = false_alarm_rate(alarm_times_s, duration_h=eval_s / 3600.0, conf=0.95)
    summary = {
        "source": (
            "SIM (accelerated orbit, production PeriodicBaseline config)"
            if not use_short_warmup else "SIM (short-warmup preset)"
        ),
        "detector_config": det_summary,
        "seed": seed,
        "warmup_s": warmup_s,
        "duration_h": round(far.duration_h, 4),
        "n_alarms": far.count,
        "rate_per_h": far.rate_per_h,
        "upper95_per_h": far.upper95_per_h,
        "alarms": alarm_records[:20],
        "hw_status": "PENDING — real physical hardware >= 10 h clean runs require Stage 2 bring-up.",
    }
    clean_ch_h = sum(len(z) for z in clean_z_traces) / 3600.0
    uniq_infl = sorted(set(inflations.values()))
    amoc_cfg = {
        "preset": preset_label,
        "periodic_baseline": not use_short_warmup,
        "whitener_sigma_inflation": uniq_infl[0] if len(uniq_infl) == 1 else uniq_infl,
        "whitener_sigma_inflation_by_role": {
            "interior": det_summary["thermal_interior"]["whitener_sigma_inflation"],
            "exterior": det_summary["thermal_exterior"]["whitener_sigma_inflation"],
        },
        "mean_track_enabled": False,
        "mean_track_note": "AMOC freezes mu after warm-up; live AnomalyStage adds 1800 s gated mean tracking.",
        "warmup_s": warmup_s - fit_start_s,
        "n_thermal_nodes": len(clean_z_traces),
        "clean_duration_h": round(eval_s / 3600.0, 4),
        "clean_channel_hours": round(clean_ch_h, 4),
        "n_fault_traces": len(fault_z_traces),
        "far_unit": "alarms / channel-hour",
        "cusum_k": 0.5,
        "dt_s": 1.0,
    }
    return summary, clean_z_traces, fault_z_traces, amoc_cfg


def _curve_point_dict(pt: CurvePoint) -> dict[str, Any]:
    return {
        "h": pt.h,
        "design_arl0_s": pt.design_arl0_s,
        "far_per_h": pt.far_per_h,
        "far_upper95_per_h": pt.far_upper95_per_h,
        "n_false_alarms": pt.n_false_alarms,
        "median_delay_s": pt.median_delay_s,
        "mean_delay_s": pt.mean_delay_s,
        "missed_frac": pt.missed_frac,
        "n_faults": pt.n_faults,
    }


def run_detection_benchmark(
    n_trials: int = 42,
    seed: int = 2026,
    clean_hours: float = 10.0,
    h_values: Sequence[float] = DEFAULT_H_VALUES,
    use_short_warmup_far: bool = False,
) -> DetectionBenchmarkResult:
    """Run the full Stage 3 §13 detection benchmark suite."""
    base_pcfg = _load_plant_cfg()
    twin_ref = TwinStage.from_yaml(
        SPACECRAFT_YAML, step_s=1.0, decimation=1, ensemble=0, assim_gain_per_s=1.0 / 3600.0,
    )
    anom_ref = _make_anomaly_stage(twin_ref, SHORT_WARMUP_PRESET)
    trial_det_cfg = _summarize_detector_preset(twin_ref, anom_ref, "SHORT_WARMUP_PRESET")

    specs = build_trial_specs(n_trials=n_trials, seed=seed, warmup_s=360.0)
    trials = [_run_trial(sp, base_pcfg) for sp in specs]

    limit_leads = [
        r["lead_time_s"] for r in trials
        if r["above_floor"] and r["lead_time_s"] is not None and math.isfinite(r["lead_time_s"])
    ]
    thermal_leads = [
        r["lead_time_s"] for r in trials
        if r["above_floor"] and r["detect_class"] == "thermal"
        and r["lead_time_s"] is not None and math.isfinite(r["lead_time_s"])
    ]
    power_leads = [
        r["lead_time_s"] for r in trials
        if r["above_floor"] and r["detect_class"] == "power"
        and r["lead_time_s"] is not None and math.isfinite(r["lead_time_s"])
    ]

    above = [r for r in trials if r["above_floor"]]
    below = [r for r in trials if r["below_floor"]]
    missed_above = [r for r in above if not r["detected_before_limit"]]
    missed_below = [r for r in below if r["detect_delay_s"] is None]
    missed_all = [r for r in trials if not r["detected_before_limit"]]

    cross_by_node = dict(sorted(Counter(
        r["limit_cross_node"] for r in trials if r["limit_cross_node"] is not None
    ).items()))
    th_cross_by_node = dict(sorted(Counter(
        r["limit_cross_node"] for r in trials
        if r["detect_class"] == "thermal" and r["limit_cross_node"] is not None
    ).items()))

    detected_above = [r for r in above if r["detect_class"] is not None]
    n_det = len(detected_above) or 1
    share = {
        "power_pct": round(100.0 * sum(1 for r in detected_above if r["detect_class"] == "power") / n_det, 2),
        "thermal_pct": round(100.0 * sum(1 for r in detected_above if r["detect_class"] == "thermal") / n_det, 2),
        "other_pct": round(
            100.0 * sum(1 for r in detected_above if r["detect_class"] not in ("power", "thermal")) / n_det, 2,
        ),
    }

    amoc_specs = [
        sp for sp in specs
        if sp.fault in ("heatsink_degraded", "regulator_efficiency_drop") and sp.above_floor
    ]
    clean_far, clean_z_traces, fault_z_traces, amoc_cfg = run_clean_far_sim(
        duration_h=clean_hours,
        seed=seed + 1,
        use_short_warmup=use_short_warmup_far,
        amoc_fault_specs=amoc_specs,
    )
    curve_pts = delay_far_curve(
        clean_z_traces, fault_z_traces, h_values, k=0.5, dt_s=1.0, warmup=0, prewhiten=False,
    )

    cfg_h = config_hash(list(DETECTION_CONFIG_FILES))
    cfg_files = [str(p.relative_to(REPO_ROOT)) for p in DETECTION_CONFIG_FILES]
    sha = git_sha()
    honest_framing = [
        ("All numbers in this benchmark are generated in SIM mode against the perturbed RC truth plant; "
         "real physical hardware >= 10 h clean runs are still pending Stage 2 hardware bring-up."),
        ("Lead time t_limit_cross - t_detect uses a counterfactual limit crossing (no supervisor load-shedding) "
         "against the operational red limits (limit_c) in config/thermal/spacecraft.yaml."),
        ("Channel share reflects the trial-class allocation (power-visible parasitic_load vs thermal-only "
         "heatsink_degraded / regulator_efficiency_drop) and credits only target-relevant channels, so "
         "unrelated false alarms are never credited as fault detections."),
    ]

    return DetectionBenchmarkResult(
        seed=seed,
        n_trials=len(trials),
        lead_time_stats_s=_dist_stats(limit_leads),
        thermal_first_lead_stats_s=_dist_stats(thermal_leads),
        power_first_lead_stats_s=_dist_stats(power_leads),
        missed_detection={
            "n_total": len(trials),
            "n_above_floor": len(above),
            "n_missed_above_floor": len(missed_above),
            "missed_rate_above_floor": len(missed_above) / len(above) if above else 0.0,
            "n_below_floor": len(below),
            "n_missed_below_floor": len(missed_below),
            "n_detected_below_floor": len(below) - len(missed_below),
            "n_missed_all": len(missed_all),
            "missed_rate_all": len(missed_all) / len(trials) if trials else 0.0,
            "n_limit_crossing": sum(1 for r in above if r["limit_cross_s"] is not None),
            "n_non_limit_detected": sum(
                1 for r in above if r["limit_cross_s"] is None and r["detect_delay_s"] is not None
            ),
            "limit_cross_by_node": cross_by_node,
            "thermal_first_cross_by_node": th_cross_by_node,
            "n_off_target_false_alarms": sum(len(r["off_target_false_alarms"]) for r in trials),
        },
        channel_share=share,
        clean_far_sim=clean_far,
        amoc_curve=[_curve_point_dict(pt) for pt in curve_pts],
        amoc_config=amoc_cfg,
        trial_detector_config=trial_det_cfg,
        detection_floors=DETECTION_FLOORS,
        trials=trials,
        config_hash=cfg_h,
        config_files=cfg_files,
        git_sha=sha,
        honest_framing=honest_framing,
    )


def render_delay_far_svg(result: DetectionBenchmarkResult | dict[str, Any]) -> str:
    """Render a dark-themed standalone SVG plot of the AMOC curve and lead-time distribution."""
    data = result.to_dict() if isinstance(result, DetectionBenchmarkResult) else result
    pts = [p for p in data["amoc_curve"] if p["median_delay_s"] is not None]
    trials = [r for r in data["trials"] if r.get("above_floor", True)]
    amoc_cfg = data.get("amoc_config") or {}
    is_prod_amoc = bool(amoc_cfg.get("periodic_baseline", False))
    infl = amoc_cfg.get("whitener_sigma_inflation", "?")
    ch_h = amoc_cfg.get("clean_channel_hours", 0.0)
    n_nodes = amoc_cfg.get("n_thermal_nodes", 0)
    width, height = 980, 440

    lx0, ly0, lw, lh = 78, 72, 470, 290
    rx0, ry0, rw, rh = 620, 72, 320, 290

    # Clamp 0.0/h points cleanly to far_floor = 0.05 (matching the "<=0.05" tick label).
    far_floor = 0.05
    far_vals = [max(p["far_per_h"] or 0.0, far_floor) for p in pts] or [far_floor, 10.0]
    upper_vals = [max(p["far_upper95_per_h"] or 0.0, far_floor) for p in pts] or [10.0]
    x_min = math.log10(min(0.04, min(far_vals) * 0.8))
    x_max = math.log10(max(12.0, max(max(far_vals), max(upper_vals)) * 1.25))
    max_d = max((p["median_delay_s"] for p in pts), default=10.0)
    y_max = max(6.0, max_d * 1.35)

    def sx(far: float) -> float:
        lv = math.log10(max(far, far_floor))
        return lx0 + (lv - x_min) / (x_max - x_min) * lw

    def sy(delay_s: float) -> float:
        return ly0 + lh - min(max(delay_s, 0.0), y_max) / y_max * lh

    amoc_sub = (
        f"PeriodicBaseline, infl={infl}x, {ch_h:g} ch·h ({n_nodes} nodes)"
        if is_prod_amoc
        else f"short-warmup, infl={infl}x, {ch_h:g} ch·h ({n_nodes} nodes)"
    )

    lines: list[str] = [
        (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" '
         f'width="{width}" height="{height}" role="img" aria-label="ZVEZDA AMOC and Lead Time">'),
        "<style>",
        "  text { font-family: ui-monospace, SFMono-Regular, Menlo, Monaco, Consolas, monospace; }",
        "  .title { fill: #e6edf3; font-size: 16px; font-weight: 700; }",
        "  .subtitle { fill: #8b949e; font-size: 11px; }",
        "  .panel-title { fill: #c9d1d9; font-size: 12px; font-weight: 600; }",
        "  .axis-label { fill: #9fb1c6; font-size: 10.5px; }",
        "  .tick { fill: #7d8590; font-size: 10px; }",
        "  .annot { fill: #c9d1d9; font-size: 9.5px; }",
        "  .grid { stroke: #1f2937; stroke-width: 1; }",
        "  .frame { fill: #111822; stroke: #263241; stroke-width: 1.2; }",
        "</style>",
        f'<rect width="{width}" height="{height}" fill="#0b0f14"/>',
        '<text x="32" y="30" class="title">ZVEZDA — Detection Delay vs False Alarm Rate (AMOC) &amp; Lead Time</text>',
        (f'<text x="32" y="48" class="subtitle">SIM benchmark (N={data["n_trials"]} seeded injections, '
         f'config {html.escape(str(data["config_hash"])[:7])}, git {html.escape(str(data["git_sha"])[:7])}) '
         f'— real HW ≥10 h clean run pending Stage 2</text>'),
        f'<rect x="{lx0}" y="{ly0}" width="{lw}" height="{lh}" rx="6" class="frame"/>',
        f'<rect x="{rx0}" y="{ry0}" width="{rw}" height="{rh}" rx="6" class="frame"/>',
        f'<text x="{lx0}" y="{ly0 - 12}" class="panel-title">AMOC Curve ({html.escape(amoc_sub)})</text>',
        f'<text x="{rx0}" y="{ry0 - 12}" class="panel-title">Lead Time to Red Limit (t_cross − t_detect)</text>',
    ]

    for xv in (0.05, 0.1, 0.3, 1.0, 3.0, 10.0, 30.0, 100.0):
        if math.log10(xv) < x_min - 1e-6 or math.log10(xv) > x_max + 1e-6:
            continue
        px = sx(xv)
        lines.append(f'<line x1="{px:.1f}" y1="{ly0}" x2="{px:.1f}" y2="{ly0 + lh}" class="grid"/>')
        lbl = "≤0.05" if xv == 0.05 else f"{xv:g}"
        lines.append(f'<text x="{px:.1f}" y="{ly0 + lh + 16}" text-anchor="middle" class="tick">{lbl}</text>')

    y_step = 1.0 if y_max <= 8.0 else 2.0 if y_max <= 16.0 else 5.0 if y_max <= 35.0 else (
        max(10.0, math.ceil((y_max / 5.0) / 10.0) * 10.0)
    )
    yv = 0.0
    while yv <= y_max + 1e-6:
        py = sy(yv)
        lines.append(f'<line x1="{lx0}" y1="{py:.1f}" x2="{lx0 + lw}" y2="{py:.1f}" class="grid"/>')
        lines.append(f'<text x="{lx0 - 8}" y="{py + 3.5:.1f}" text-anchor="end" class="tick">{yv:g}</text>')
        yv += y_step

    tx = sx(1.0)
    lines.append(
        f'<line x1="{tx:.1f}" y1="{ly0}" x2="{tx:.1f}" y2="{ly0 + lh}" '
        f'stroke="#ef4444" stroke-width="1.3" stroke-dasharray="5,4"/>'
    )
    lines.append(
        f'<text x="{tx + 5:.1f}" y="{ly0 + 16}" fill="#f87171" font-size="9.5">Target &lt; 1/h</text>'
    )

    # Error bars, curve polyline, points, and collision-free labels.
    if pts:
        poly_coords = " ".join(
            f"{sx(max(p['far_per_h'] or 0.0, far_floor)):.1f},{sy(p['median_delay_s']):.1f}" for p in pts
        )
        lines.append(
            f'<polyline points="{poly_coords}" fill="none" stroke="#38bdf8" stroke-width="2.4" '
            f'stroke-linejoin="round" stroke-linecap="round"/>'
        )
        label_items: list[tuple[float, float, str, str]] = []
        for p in pts:
            x1 = sx(max(p["far_per_h"] or 0.0, far_floor))
            x2 = sx(max(p["far_upper95_per_h"] or 0.0, far_floor))
            py = sy(p["median_delay_s"])
            is_op = abs(p["h"] - 12.65) < 0.1
            color = "#f97316" if is_op else "#38bdf8"
            r = 6.0 if is_op else 4.0
            lines.append(
                f'<line x1="{x1:.1f}" y1="{py:.1f}" x2="{x2:.1f}" y2="{py:.1f}" '
                f'stroke="#64748b" stroke-width="1.2" opacity="0.8"/>'
            )
            lines.append(
                f'<circle cx="{x1:.1f}" cy="{py:.1f}" r="{r}" fill="{color}" '
                f'stroke="#0b0f14" stroke-width="1.5"/>'
            )
            if is_op or p in (pts[0], pts[-1]):
                lbl = f"h={p['h']:g}" + (" (prod)" if (is_op and is_prod_amoc) else "")
                if (p["far_per_h"] or 0.0) == 0.0:
                    lbl += " [0/h]"
                label_items.append((x1, py, lbl, color))

        # Stagger nearby labels vertically so clamped 0/h points never collide.
        placed: list[tuple[float, float]] = []
        for x1, py, lbl, color in sorted(label_items, key=lambda it: (it[0], it[1])):
            anchor = "start" if x1 < lx0 + lw * 0.72 else "end"
            dx = 9.0 if anchor == "start" else -9.0
            lx_pos = x1 + dx
            ly_pos = py - 9.0
            while any(abs(lx_pos - px0) < 95.0 and abs(ly_pos - py0) < 13.0 for px0, py0 in placed):
                ly_pos -= 13.5
            ly_pos = max(ly0 + 13.0, min(ly0 + lh - 6.0, ly_pos))
            placed.append((lx_pos, ly_pos))
            lines.append(
                f'<text x="{lx_pos:.1f}" y="{ly_pos:.1f}" text-anchor="{anchor}" '
                f'fill="{color}" font-size="9.5">{html.escape(lbl)}</text>'
            )

    lines.append(
        f'<text x="{lx0 + lw / 2:.1f}" y="{ly0 + lh + 38}" text-anchor="middle" '
        f'class="axis-label">False Alarm Rate [alarms / channel-hour] (log; ≤0.05 floor; 95% UB whiskers)</text>'
    )
    lines.append(
        f'<text x="20" y="{ly0 + lh / 2:.1f}" text-anchor="middle" class="axis-label" '
        f'transform="rotate(-90 20 {ly0 + lh / 2:.1f})">Median Detection Delay [s]</text>'
    )

    # Right panel: Lead time distribution (Thermal-first, Power-first, Combined)
    groups = [
        ("Thermal-first", "#38bdf8", [
            r["lead_time_s"] for r in trials
            if r["detect_class"] == "thermal" and r["lead_time_s"] is not None
        ]),
        ("Power-first", "#f59e0b", [
            r["lead_time_s"] for r in trials
            if r["detect_class"] == "power" and r["lead_time_s"] is not None
        ]),
        ("Combined", "#10b981", [
            r["lead_time_s"] for r in trials if r["lead_time_s"] is not None
        ]),
    ]
    all_finite = [v for _, _, vals in groups for v in vals if math.isfinite(v)]
    lt_max = max(120.0, max(all_finite, default=120.0) * 1.12)

    def sy_lt(val: float) -> float:
        return ry0 + rh - min(max(val, 0.0), lt_max) / lt_max * rh

    lt_step = max(50.0, math.ceil((lt_max / 5.0) / 100.0) * 100.0)
    lv = 0.0
    while lv <= lt_max + 1e-6:
        py = sy_lt(lv)
        lines.append(f'<line x1="{rx0}" y1="{py:.1f}" x2="{rx0 + rw}" y2="{py:.1f}" class="grid"/>')
        lines.append(f'<text x="{rx0 - 7}" y="{py + 3.5:.1f}" text-anchor="end" class="tick">{lv:.0f}</text>')
        lv += lt_step

    py30 = sy_lt(30.0)
    lines.append(
        f'<line x1="{rx0}" y1="{py30:.1f}" x2="{rx0 + rw}" y2="{py30:.1f}" '
        f'stroke="#ef4444" stroke-width="1.2" stroke-dasharray="5,4"/>'
    )
    lines.append(
        f'<text x="{rx0 + rw - 6}" y="{py30 - 5:.1f}" text-anchor="end" fill="#f87171" font-size="9">'
        f'Target ≥ 30 s</text>'
    )

    col_w = rw / len(groups)
    for idx, (label, color, vals) in enumerate(groups):
        cx = rx0 + (idx + 0.5) * col_w
        if vals:
            arr = np.asarray(vals, dtype=float)
            p10, med, p90 = np.percentile(arr, [10, 50, 90])
            mn, mx = float(np.min(arr)), float(np.max(arr))
            lines.append(
                f'<line x1="{cx:.1f}" y1="{sy_lt(mn):.1f}" x2="{cx:.1f}" y2="{sy_lt(mx):.1f}" '
                f'stroke="{color}" stroke-width="1.4" opacity="0.65"/>'
            )
            y_top, y_bot = sy_lt(float(p90)), sy_lt(float(p10))
            box_h = max(3.0, y_bot - y_top)
            lines.append(
                f'<rect x="{cx - 18:.1f}" y="{y_top:.1f}" width="36" height="{box_h:.1f}" '
                f'fill="{color}" fill-opacity="0.28" stroke="{color}" stroke-width="1.6" rx="3"/>'
            )
            ym = sy_lt(float(med))
            lines.append(
                f'<line x1="{cx - 21:.1f}" y1="{ym:.1f}" x2="{cx + 21:.1f}" y2="{ym:.1f}" '
                f'stroke="#f8fafc" stroke-width="2.2"/>'
            )
            lines.append(
                f'<text x="{cx:.1f}" y="{max(ry0 + 14, y_top - 6):.1f}" text-anchor="middle" '
                f'fill="{color}" font-size="9.5">med {med:.0f} s</text>'
            )
            for j, v in enumerate(vals):
                dx = ((j % 5) - 2) * 4.5
                lines.append(
                    f'<circle cx="{cx + dx:.1f}" cy="{sy_lt(float(v)):.1f}" r="2.2" '
                    f'fill="{color}" fill-opacity="0.85"/>'
                )
        lines.append(f'<text x="{cx:.1f}" y="{ry0 + rh + 16}" text-anchor="middle" class="tick">{label}</text>')
        lines.append(f'<text x="{cx:.1f}" y="{ry0 + rh + 30}" text-anchor="middle" class="annot">n={len(vals)}</text>')

    lines.append(
        f'<text x="{rx0 - 44}" y="{ry0 + rh / 2:.1f}" text-anchor="middle" class="axis-label" '
        f'transform="rotate(-90 {rx0 - 44} {ry0 + rh / 2:.1f})">Lead Time [s]</text>'
    )

    far_info = data["clean_far_sim"]
    share = data["channel_share"]
    missed = data["missed_detection"]
    lines.append(
        f'<text x="32" y="{height - 16}" class="subtitle">'
        f'Clean {far_info["duration_h"]:g} h SIM: {far_info["n_alarms"]} '
        f'{"alarm" if far_info["n_alarms"] == 1 else "alarms"} '
        f'(rate {far_info["rate_per_h"]:.2f}/h, 95% UB {far_info["upper95_per_h"]:.2f}/h)  |  '
        f'Missed (&gt;floor): {missed["n_missed_above_floor"]}/{missed["n_above_floor"]} '
        f'({100 * missed["missed_rate_above_floor"]:.1f}%)  |  '
        f'First channel: power {share["power_pct"]:.1f}% / thermal {share["thermal_pct"]:.1f}%'
        f'</text>'
    )
    lines.append("</svg>")
    return "\n".join(lines) + "\n"
