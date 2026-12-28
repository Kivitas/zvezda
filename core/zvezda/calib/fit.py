"""Least-squares calibration of the lab RC network (plan.md 6.4).

Objective (MAP with log-normal priors centred on the config values)::

    sum_runs sum_k sum_i ((y_hat_ki(theta) - y_ki) / sigma_y)^2  +  sum_j (theta_j / sigma_prior_j)^2

``y`` = probe readings on the run grid, ``y_hat`` = :class:`~zvezda.calib.model.LabModel` driven by
the applied loads and the room temperature. Solved with ``scipy.optimize.least_squares`` (TRF, box
bounds on the log parameters); the Jacobian is one batched forward run per iteration.

Uncertainty: ``cov = s^2 * f_ac * (J^T J)^-1`` with ``J`` the Jacobian of all rows (data + prior)
at the optimum, ``s^2`` the reduced chi-square of the data rows, and ``f_ac = (1 + rho)/(1 - rho)``
the variance inflation for the mean lag-1 autocorrelation ``rho`` of the residuals (model error makes
neighbouring samples far from independent; without it the sigmas would be over-optimistic by
``sqrt(f_ac)``). Identifiability warnings: posterior/prior sigma ratio > 0.5 (the data hardly
constrain the parameter), |correlation| > 0.95 between two parameters, or a parameter at a bound.
"""
from __future__ import annotations

import copy
import datetime as _dt
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from scipy.optimize import least_squares

from zvezda.twin import PowerModel, ThermalNetwork

from .data import RunData, file_sha256
from .metrics import simulate_network, steady_mask, summarize, tracking_metrics
from .model import LabModel
from .overlay import apply_overrides, write_overlay

POSTERIOR_PRIOR_RATIO_WARN = 0.5
CORRELATION_WARN = 0.95
UNCERTAINTY_FLOOR = 0.02


@dataclass
class CalibrationResult:
    """Outcome of :func:`calibrate`."""
    model: LabModel
    theta: np.ndarray
    sigma: np.ndarray               # posterior 1-sigma (autocorrelation-corrected), theta units
    sigma_naive: np.ndarray         # without the autocorrelation correction
    corr: np.ndarray
    overrides: dict[str, Any]
    fit_rmse_c: dict[str, float]
    holdout: dict[str, Any]
    warnings: list[str]
    stats: dict[str, Any]
    base_cfg: dict[str, Any] = field(repr=False, default_factory=dict)
    runs: dict[str, list[dict[str, Any]]] = field(default_factory=dict)

    def parameters(self) -> list[dict[str, Any]]:
        """Per parameter: name, base, fitted value, relative (log) or absolute 1-sigma, prior sigma."""
        out = []
        for j, p in enumerate(self.model.params):
            if p.log:
                val = p.base * math.exp(self.theta[j])
                out.append({"name": p.name, "base": p.base, "value": val, "scale": math.exp(self.theta[j]),
                            "sigma_rel": float(self.sigma[j]), "prior_sigma_rel": p.prior_sigma})
            else:
                out.append({"name": p.name, "base": 0.0, "value": float(self.theta[j]),
                            "sigma_c": float(self.sigma[j]), "prior_sigma_c": p.prior_sigma})
        return out

    def value(self, name: str) -> float:
        """Fitted value of one parameter (physical units, or degC for offsets)."""
        return next(p["value"] for p in self.parameters() if p["name"] == name)

    def calibrated_cfg(self) -> dict[str, Any]:
        """Base config with the overrides applied."""
        return apply_overrides(self.base_cfg, self.overrides)

    def report(self) -> dict[str, Any]:
        """Plain-data report (stored in the overlay's ``calibration.report``)."""
        env = self.model.env
        ph = self.model.physical(self.theta[None, :])
        area = float(np.sum(self.model.area0))
        h_eff = float(np.sum(self.model.h * ph["A"][0]) / area) if area > 0 else 0.0
        return {"stats": self.stats, "h_effective_w_m2k": h_eff, "h_config_w_m2k": float(env.h_w_m2k),
                "parameters": self.parameters(), "fit_rmse_c": self.fit_rmse_c, "holdout": self.holdout,
                "warnings": list(self.warnings)}

    def to_markdown(self) -> str:
        """Human-readable fit report."""
        lines = ["# Lab-rig calibration report", ""]
        s = self.stats
        lines.append(f"Fit: {s['n_data']} samples, {s['n_params']} parameters, {s['nfev']} evaluations, "
                     f"reduced chi2 {s['reduced_chi2']:.3g} (sigma_y {s['sigma_y_c']} degC), "
                     f"residual lag-1 autocorrelation {s['rho_lag1']:.3f} -> sigma x{math.sqrt(s['f_ac']):.2f}.")
        lines += ["", "| parameter | base | fitted | 1-sigma | prior |", "|---|---|---|---|---|"]
        for p in self.parameters():
            if "sigma_rel" in p:
                lines.append(f"| {p['name']} | {p['base']:.4g} | {p['value']:.4g} (x{p['scale']:.3f}) | "
                             f"{100 * p['sigma_rel']:.1f} % | {100 * p['prior_sigma_rel']:.0f} % |")
            else:
                lines.append(f"| {p['name']} | 0 | {p['value']:+.3f} degC | {p['sigma_c']:.3f} degC | "
                             f"{p['prior_sigma_c']:.2f} degC |")
        lines += ["", "| node | fit RMSE | hold-out RMSE before | after | after, steady max | after, bias-corrected |",
                  "|---|---|---|---|---|---|"]
        corr_ = (self.holdout.get("after_bias_corrected") or {}).get("per_node", {})
        before = (self.holdout.get("before") or {}).get("per_node", {})
        after = (self.holdout.get("after") or {}).get("per_node", {})
        for nid, v in self.fit_rmse_c.items():
            b = before.get(nid, {}).get("rmse")
            a = after.get(nid, {})
            sm = a.get("steady_max")
            c = corr_.get(nid, {}).get("rmse")
            lines.append(f"| {nid} | {v:.3f} | {'' if b is None else f'{b:.3f}'} | "
                         f"{'' if not a else f'{a['rmse']:.3f}'} | {'' if sm is None else f'{sm:.3f}'} | "
                         f"{'' if c is None else f'{c:.3f}'} |")
        if self.holdout:
            sb = self.holdout["before"]["summary"]
            sa = self.holdout["after"]["summary"]
            lines += ["", (f"Hold-out worst-node RMSE {sb['rmse_max']:.3f} -> {sa['rmse_max']:.3f} degC; "
                           f"steady-state max {_f(sb['steady_max'])} -> {_f(sa['steady_max'])} degC; ZV-TH-001 "
                           f"{'PASS' if sa['zv_th_001_pass'] else 'FAIL'}.")]
        if self.warnings:
            lines += ["", "Warnings:", *[f"- {w}" for w in self.warnings]]
        return "\n".join(lines) + "\n"


def _f(x: float | None) -> str:
    return "n/a" if x is None else f"{x:.3f}"


def _stack_data(runs: Sequence[RunData], model: LabModel) -> tuple[list[np.ndarray], list[np.ndarray], int]:
    masks, ys = [], []
    for r in runs:
        if r.node_ids != model.net.node_ids:
            raise ValueError("run node ids differ from the network")
        m = np.isfinite(r.meas_c)
        masks.append(m)
        ys.append(r.meas_c[m])
    return masks, ys, int(sum(int(m.sum()) for m in masks))


def calibrate(base: str | Path | Mapping[str, Any], fit_runs: Sequence[RunData],
              holdout_runs: Sequence[RunData] = (), *, sigma_y_c: float = 0.1,
              fit: Mapping[str, bool] | None = None, prior_sigma: Mapping[str, float] | None = None,
              prior_weight: float = 1.0, max_nfev: int = 60, fd_step: float = 1e-4,
              init: str = "auto", soak_tol_c: float = 0.75, verbose: int = 0) -> CalibrationResult:
    """Fit the lab network to recorded runs; evaluate on hold-out runs (see module docstring).

    ``fit`` switches parameter families on/off (``C, G, A, M, R, bias, room``; ``room`` is off by
    default), ``prior_sigma`` overrides prior widths per family. ``init``: initial state of each run,
    ``"measured"`` (first readings minus fitted biases), ``"room"`` (the run starts from a cold soak:
    every node at room temperature, which pins the probe biases), or ``"auto"`` = ``"room"`` for runs
    whose first readings all lie within ``soak_tol_c`` of the room temperature. Hold-out evaluation uses the real
    :class:`ThermalNetwork` built from base (before) and base + overrides (after), open loop.
    """
    if not fit_runs:
        raise ValueError("need at least one fit run")
    if isinstance(base, Mapping):
        base_cfg = copy.deepcopy(dict(base))
    else:
        import yaml

        with open(base, encoding="utf-8") as f:
            base_cfg = yaml.safe_load(f)
    net = ThermalNetwork.from_dict(base_cfg)
    power = PowerModel.from_dict(base_cfg)
    probed = sorted({nid for r in fit_runs for i, nid in enumerate(r.node_ids) if np.isfinite(r.meas_c[:, i]).any()},
                    key=net.node_ids.index)
    model = LabModel(net, fit=fit, prior_sigma=prior_sigma, probed=probed)
    heats = [r.heat_w(power, net) for r in fit_runs]
    inits = [_init_mode(r, init, soak_tol_c) for r in fit_runs]
    masks, ys, n_data = _stack_data(fit_runs, model)
    psig = model.prior_sigma()
    w_prior = math.sqrt(prior_weight)

    def predict(theta_batch: np.ndarray) -> np.ndarray:
        parts = []
        for r, h, m, im in zip(fit_runs, heats, masks, inits):
            sim = model.simulate(theta_batch, r, h, init=im)   # (M, N, n)
            parts.append(sim[:, m])
        return np.concatenate(parts, axis=1)                   # (M, n_data)

    y = np.concatenate(ys)

    def fun(theta: np.ndarray) -> np.ndarray:
        r = (predict(theta[None, :])[0] - y) / sigma_y_c
        return np.concatenate([r, w_prior * theta / psig])

    def jac(theta: np.ndarray) -> np.ndarray:
        p = len(theta)
        steps = np.full(p, fd_step)
        _, hi = model.bounds()
        steps = np.where(theta + steps > hi, -steps, steps)
        batch = np.tile(theta, (p + 1, 1))
        batch[1:] += np.diag(steps)
        pr = predict(batch)
        Jd = ((pr[1:] - pr[0]) / steps[:, None]).T / sigma_y_c
        Jp = np.diag(w_prior / psig)
        return np.vstack([Jd, Jp])

    lo, hi = model.bounds()
    x0 = np.clip(np.zeros(model.p), lo + 1e-9, hi - 1e-9)
    sol = least_squares(fun, x0, jac=jac, bounds=(lo, hi), method="trf", x_scale="jac", max_nfev=max_nfev,
                        verbose=verbose, ftol=1e-8, xtol=1e-8, gtol=1e-8)
    theta = sol.x
    J = jac(theta)
    r_all = fun(theta)
    r_data = r_all[:n_data]
    dof = max(1, n_data - model.p)
    s2 = float(np.sum(r_data ** 2) / dof)
    # lag-1 autocorrelation of the data residuals, per run and node
    rhos = []
    off = 0
    for m in masks:
        res_grid = np.full(m.shape, np.nan)
        cnt = int(m.sum())
        res_grid[m] = r_data[off:off + cnt]
        off += cnt
        for i in range(m.shape[1]):
            e = res_grid[:, i]
            a, b = e[:-1], e[1:]
            ok = np.isfinite(a) & np.isfinite(b)
            if ok.sum() > 10 and np.std(a[ok]) > 0 and np.std(b[ok]) > 0:
                rhos.append(float(np.corrcoef(a[ok], b[ok])[0, 1]))
    rho = float(np.clip(np.mean(rhos), 0.0, 0.999)) if rhos else 0.0
    f_ac = (1.0 + rho) / (1.0 - rho)
    # rows of J are scaled by 1/sigma_y; the data rows' variance is s2 (not 1): scale those rows only
    s2_eff = max(s2, 1e-12)
    Jd, Jp = J[:n_data], J[n_data:]
    info = (Jd.T @ Jd) / (s2_eff * f_ac) + Jp.T @ Jp
    cov = np.linalg.pinv(info)
    cov_naive = np.linalg.pinv((Jd.T @ Jd) / s2_eff + Jp.T @ Jp)
    sigma = np.sqrt(np.maximum(np.diag(cov), 0.0))
    sigma_naive = np.sqrt(np.maximum(np.diag(cov_naive), 0.0))
    d = np.where(sigma > 0, sigma, 1.0)
    corr = cov / np.outer(d, d)

    warns: list[str] = []
    if not sol.success:
        warns.append(f"optimiser did not converge: {sol.message}")
    for j, p in enumerate(model.params):
        ratio = sigma[j] / p.prior_sigma if p.prior_sigma > 0 else 0.0
        if ratio > POSTERIOR_PRIOR_RATIO_WARN:
            warns.append(f"{p.name}: poorly constrained by the data (posterior/prior sigma {ratio:.2f}); "
                         f"value stays close to the prior")
        if theta[j] <= p.lower + 1e-6 or theta[j] >= p.upper - 1e-6:
            warns.append(f"{p.name}: at its bound ({theta[j]:+.3f}); the model structure may be wrong")
    for a in range(model.p):
        for b in range(a + 1, model.p):
            if abs(corr[a, b]) > CORRELATION_WARN:
                warns.append(f"{model.names[a]} and {model.names[b]} are strongly correlated "
                             f"({corr[a, b]:+.2f}): only a combination is identified")

    # fit RMSE per node (fast model, with the fitted biases)
    fit_rmse: dict[str, float] = {}
    acc = np.zeros(net.n)
    cnt = np.zeros(net.n)
    for r, h, m, im in zip(fit_runs, heats, masks, inits):
        e = model.simulate(theta[None, :], r, h, init=im)[0] - r.meas_c
        e = np.where(m, e, 0.0)
        acc += np.sum(e * e, axis=0)
        cnt += m.sum(axis=0)
    for i, nid in enumerate(net.node_ids):
        if cnt[i]:
            fit_rmse[nid] = float(math.sqrt(acc[i] / cnt[i]))

    overrides = model.overrides(theta)
    overrides["uncertainty"] = _posterior_uncertainty(model, sigma, base_cfg)
    ph = model.physical(theta[None, :])
    bias = {nid: float(f"{ph['bias'][0, i]:.4g}") for i, nid in enumerate(net.node_ids) if nid in probed}
    if any(p.family == "bias" for p in model.params):
        overrides["probe_bias_c"] = bias
    result = CalibrationResult(model=model, theta=theta, sigma=sigma, sigma_naive=sigma_naive, corr=corr,
                               overrides=overrides, fit_rmse_c=fit_rmse, holdout={}, warnings=warns,
                               stats={"n_data": n_data, "n_params": model.p, "nfev": int(sol.nfev),
                                      "status": int(sol.status), "cost": float(sol.cost),
                                      "init": inits, "reduced_chi2": s2, "sigma_y_c": sigma_y_c, "rho_lag1": rho, "f_ac": f_ac},
                               base_cfg=base_cfg,
                               runs={"fit": [dict(r.source, duration_s=r.duration_s) for r in fit_runs],
                                     "holdout": [dict(r.source, duration_s=r.duration_s) for r in holdout_runs]})
    if holdout_runs:
        result.holdout = evaluate(base_cfg, result.calibrated_cfg(), holdout_runs,
                                  probe_bias_c=overrides.get("probe_bias_c"))
    return result


def _init_mode(run: RunData, init: str, tol_c: float) -> str:
    if init in ("measured", "room"):
        return init
    if init != "auto":
        raise ValueError("init must be auto, measured or room")
    first = run.initial_temps_c()
    return "room" if float(np.max(np.abs(first - run.room_c[0]))) <= tol_c else "measured"


def _posterior_uncertainty(model: LabModel, sigma: np.ndarray, base_cfg: Mapping[str, Any]) -> dict[str, float]:
    """Ensemble uncertainty after calibration: RMS posterior sigma per family, floored, capped at the base."""
    base_u = dict(base_cfg.get("uncertainty") or {})
    out: dict[str, float] = {}
    for fam, key in (("C", "c_rel"), ("G", "g_rel"), ("A", "env_rel"), ("R", "rad_rel")):
        s = [sigma[j] for j, p in enumerate(model.params) if p.family == fam]
        if not s:
            continue
        v = float(np.sqrt(np.mean(np.square(s))))
        cap = float(base_u.get(key, v))
        out[key] = round(min(cap, max(UNCERTAINTY_FLOOR, v)), 4)
    return out


def evaluate(base_cfg: Mapping[str, Any], calibrated_cfg: Mapping[str, Any], runs: Sequence[RunData],
             skip_s: float = 0.0, probe_bias_c: Mapping[str, float] | None = None) -> dict[str, Any]:
    """Open-loop tracking on ``runs``: nominal (``before``) and calibrated (``after``) network.

    Both compare the raw probe readings with the twin, as the deployed ``TwinStage`` does (it does not
    know probe biases). With ``probe_bias_c`` also ``after_bias_corrected``: readings minus the fitted
    biases, i.e. the physical tracking error of the calibrated model.
    """
    out: dict[str, Any] = {}
    cases: list[tuple[str, Mapping[str, Any], Mapping[str, float] | None]] = [
        ("before", base_cfg, None), ("after", calibrated_cfg, None)]
    if probe_bias_c:
        cases.append(("after_bias_corrected", calibrated_cfg, probe_bias_c))
    for label, cfg, bias in cases:
        net = ThermalNetwork.from_dict(cfg)
        power = PowerModel.from_dict(cfg)
        b = np.array([float((bias or {}).get(nid, 0.0)) for nid in net.node_ids])
        meas_parts = [r.meas_c - b for r in runs]
        pred_parts = [simulate_network(net, power, r, T0_c=r.initial_temps_c() - b) for r in runs]
        steady_parts = [steady_mask(m_r, r.dt_s) for m_r, r in zip(meas_parts, runs)]
        meas = np.concatenate(meas_parts)
        pred = np.concatenate(pred_parts)
        steady = np.concatenate(steady_parts)
        per = tracking_metrics(meas, pred, net.node_ids, runs[0].dt_s, skip_s=skip_s, steady=steady)
        out[label] = {"per_node": per, "summary": summarize(per)}
    return out


def write_calibration(result: CalibrationResult, out_dir: str | Path, label: str | None = None, *,
                      base_path: str | Path | None = None, name: str = "lab_rig") -> Path:
    """Write ``<out_dir>/<name>.<label>.yaml`` with provenance (recording hashes, git sha, config hash)."""
    from zvezda.record import config_hash, git_sha

    label = label or _dt.datetime.now(_dt.UTC).strftime("%Y%m%d")
    meta: dict[str, Any] = {
        "label": label,
        "created_utc": _dt.datetime.now(_dt.UTC).isoformat(timespec="seconds"),
        "base": _rel(base_path) if base_path else "",
        "base_sha256": file_sha256(base_path) if base_path else "",
        "config_hash": config_hash([base_path]) if base_path else "",
        "git_sha": git_sha(),
        "method": "MAP least squares on log-parameters (zvezda.calib.fit), backward Euler RC model",
        "recordings": [dict(r, path=_rel(r["path"]) if r.get("path") else "", role=role)
                       for role in ("fit", "holdout") for r in result.runs.get(role, [])],
        "report": _compact_report(result),
    }
    return write_overlay(Path(out_dir) / f"{name}.{label}.yaml", meta, result.overrides)


def _rel(path: str | Path) -> str:
    """Repository-relative path when inside the repository (portable provenance)."""
    from zvezda.sim.plant import REPO_ROOT

    p = Path(path).resolve()
    try:
        return str(p.relative_to(REPO_ROOT))
    except ValueError:
        return str(p)


def _compact_report(result: CalibrationResult) -> dict[str, Any]:
    rep = result.report()

    def r3(x: Any) -> Any:
        if isinstance(x, float):
            return float(f"{x:.4g}")
        if isinstance(x, dict):
            return {k: r3(v) for k, v in x.items()}
        if isinstance(x, list):
            return [r3(v) for v in x]
        return x

    if rep.get("holdout"):
        rep["holdout"] = {k: {"summary": v["summary"],
                              "rmse_c": {n: d["rmse"] for n, d in v["per_node"].items()},
                              "steady_max_c": {n: d["steady_max"] for n, d in v["per_node"].items()}}
                          for k, v in rep["holdout"].items()}
    return r3(rep)
