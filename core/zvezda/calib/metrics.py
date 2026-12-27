"""Tracking metrics (plan.md section 13, "twin tracking error"; requirement ZV-TH-001).

ZV-TH-001: in ``lab`` mode the twin tracks calibrated HW nodes within +-1.5 degC **in steady state**.
Steady state is operationalised here as: the node's measured temperature, smoothed by a
least-squares slope over ``window_s``, changes by less than ``rate_c_per_min``. All-sample RMSE,
95th percentile and maximum are reported as well (they include transients).
"""
from __future__ import annotations

from collections.abc import Sequence
from typing import Any

import numpy as np

from zvezda.twin import LabEnvironment, PowerModel, ThermalNetwork

from .data import RunData

ZV_TH_001_LIMIT_C = 1.5
STEADY_RATE_C_PER_MIN = 0.1
STEADY_WINDOW_S = 120.0


def steady_mask(meas_c: np.ndarray, dt_s: float, window_s: float = STEADY_WINDOW_S,
                rate_c_per_min: float = STEADY_RATE_C_PER_MIN) -> np.ndarray:
    """(N, n) bool: samples whose centred ``window_s`` least-squares slope is below the rate limit."""
    N, n = meas_c.shape
    w = max(3, round(window_s / dt_s) | 1)
    half = w // 2
    x = (np.arange(w) - half) * dt_s
    out = np.zeros((N, n), dtype=bool)
    if N < w:
        return out
    for i in range(n):
        y = meas_c[:, i]
        ok = np.isfinite(y)
        y0 = np.where(ok, y, 0.0)
        # windowed sums for a slope with missing samples
        def conv(a: np.ndarray) -> np.ndarray:
            return np.convolve(a, np.ones(w), mode="valid")
        sx = np.convolve(ok.astype(float), x[::-1], mode="valid")
        sxx = np.convolve(ok.astype(float), (x * x)[::-1], mode="valid")
        s1 = conv(ok.astype(float))
        sy = conv(y0)
        sxy = np.convolve(y0, x[::-1], mode="valid")
        den = s1 * sxx - sx * sx
        with np.errstate(invalid="ignore", divide="ignore"):
            slope = np.where((den > 0) & (s1 >= w // 2), (s1 * sxy - sx * sy) / den, np.inf)
        out[half:N - half, i] = np.abs(slope) * 60.0 < rate_c_per_min
    return out & np.isfinite(meas_c)


def tracking_metrics(meas_c: np.ndarray, pred_c: np.ndarray, node_ids: Sequence[str], dt_s: float, *,
                     skip_s: float = 0.0, steady: np.ndarray | None = None) -> dict[str, dict[str, Any]]:
    """Per node: rmse, p95, max |error|, steady-state max / rmse and sample counts (degC)."""
    err = meas_c - pred_c
    k0 = round(skip_s / dt_s)
    ss = steady_mask(meas_c, dt_s) if steady is None else steady
    out: dict[str, dict[str, Any]] = {}
    for i, nid in enumerate(node_ids):
        e = err[k0:, i]
        m = np.isfinite(e)
        if not m.any():
            continue
        a = np.abs(e[m])
        s = ss[k0:, i] & m
        es = np.abs(e[s])
        out[nid] = {"rmse": float(np.sqrt(np.mean(a * a))), "p95": float(np.percentile(a, 95)),
                    "max": float(a.max()), "mean": float(np.mean(e[m])), "n": int(m.sum()),
                    "steady_max": float(es.max()) if len(es) else None,
                    "steady_rmse": float(np.sqrt(np.mean(es * es))) if len(es) else None,
                    "n_steady": int(s.sum())}
    return out


def summarize(per_node: dict[str, dict[str, Any]]) -> dict[str, Any]:
    """Worst node values and the ZV-TH-001 verdict (steady-state max <= 1.5 degC on every node)."""
    if not per_node:
        return {}
    ss = [v["steady_max"] for v in per_node.values() if v["steady_max"] is not None]
    worst_ss = max(ss) if ss else None
    return {"rmse_max": max(v["rmse"] for v in per_node.values()),
            "rmse_mean": float(np.mean([v["rmse"] for v in per_node.values()])),
            "p95_max": max(v["p95"] for v in per_node.values()),
            "abs_max": max(v["max"] for v in per_node.values()),
            "steady_max": worst_ss,
            "zv_th_001_pass": bool(worst_ss is not None and worst_ss <= ZV_TH_001_LIMIT_C)}


def simulate_network(net: ThermalNetwork, power: PowerModel, run: RunData,
                     T0_c: np.ndarray | None = None) -> np.ndarray:
    """Open-loop twin prediction (N, n) degC with the real :class:`ThermalNetwork` (backward Euler).

    Driven by the run's applied loads and room temperature, initialised from the first reading of
    each node (as :class:`~zvezda.twin.TwinStage` does). This is the twin's nominal member with
    assimilation off: the strictest tracking case.
    """
    env0 = net.environment
    if not isinstance(env0, LabEnvironment):
        raise TypeError("simulate_network needs a lab environment")
    heat = run.heat_w(power, net)
    x = net.initial_state({nid: float(v) for nid, v in zip(net.node_ids, run.initial_temps_c()
                                                           if T0_c is None else T0_c)})
    out = np.empty((run.n_steps, net.n))
    out[0] = x - 273.15
    env = env0
    room = float(env0.t_room_c)
    for k in range(1, run.n_steps):
        if abs(run.room_c[k] - room) > 1e-3:
            room = float(run.room_c[k])
            env = LabEnvironment(t_room_c=room, h_w_m2k=env0.h_w_m2k, mounts=env0.mounts,
                                 t_mount_c=room + (env0.t_mount_c - env0.t_room_c), radiation=env0.radiation)
        x = net.step(x, run.dt_s, heat[k], env, float(run.t_s[k - 1]))
        out[k] = x - 273.15
    return out
