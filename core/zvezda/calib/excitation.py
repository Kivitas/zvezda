"""Excitation design: the heater test profile an operator runs on the rig to calibrate it.

The profile is a list of timed ``SET_LOAD`` telecommands: an initial soak with the heater off (all
nodes at room temperature: identifies the probe biases), then a pseudo-random multi-level sequence of
heater steps (PRBS-like, consecutive levels always differ, both up and down steps of several sizes)
with every dwell at least ``dwell_tau_factor`` time constants of the heated node, optional steps of
secondary load groups (dummy loads) offset by half a dwell so their effect is separable, and a final
cool-down with everything at nominal and the heater off.

Safety: the highest heater level is the smallest of ``heater_max_w`` and the power whose predicted
steady state (nominal model, rise inflated by ``uncertainty_factor``) keeps every node
``limit_margin_c`` below its limit; the design is simulated and rejected if any node would come
closer than that.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from zvezda.twin import PowerModel, ThermalNetwork
from zvezda.twin.environment import K0

DEFAULTS: dict[str, Any] = {
    "heater_group": "heater_1",
    "heater_max_w": 5.0,
    "limit_margin_c": 15.0,
    "uncertainty_factor": 1.3,
    "levels": [0.0, 0.35, 0.7, 1.0],      # fractions of the safe maximum
    "dwell_tau_factor": 3.0,
    "min_dwell_s": 300.0,
    "n_steps": 10,
    "soak_s": 120.0,
    "cooldown_s": 600.0,
    "seed": 1,
    "secondary": {},                      # {group: [level_w, ...]}, stepped at half-dwell offsets
}


@dataclass(frozen=True)
class TimedTc:
    """A telecommand at ``t_s`` seconds after the profile start."""
    t_s: float
    command: str
    args: dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {"t_s": round(self.t_s, 3), "command": self.command, "args": dict(self.args)}


@dataclass
class ExcitationProfile:
    """A designed calibration run."""
    telecommands: list[TimedTc]
    duration_s: float
    heater_safe_max_w: float
    tau_heated_s: float
    dwell_s: float
    design: dict[str, Any]
    predicted_max_c: dict[str, float] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {"kind": "calibration_excitation", "duration_s": self.duration_s,
                "heater_safe_max_w": round(self.heater_safe_max_w, 4), "tau_heated_s": round(self.tau_heated_s, 1),
                "dwell_s": self.dwell_s, "design": self.design,
                "predicted_max_c": {k: round(v, 2) for k, v in self.predicted_max_c.items()},
                "telecommands": [t.to_dict() for t in self.telecommands]}

    def write(self, path: str | Path) -> Path:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with open(p, "w", encoding="utf-8") as f:
            f.write("# Calibration excitation profile (zvezda.calib.excitation). Run it with\n"
                    "#   python -m zvezda.calib run --profile <this file> --source virtual|api\n")
            yaml.safe_dump(self.to_dict(), f, sort_keys=False)
        return p

    @classmethod
    def read(cls, path: str | Path) -> ExcitationProfile:
        with open(path, encoding="utf-8") as f:
            d = yaml.safe_load(f)
        tcs = [TimedTc(float(t["t_s"]), str(t["command"]), dict(t.get("args") or {})) for t in d["telecommands"]]
        return cls(tcs, float(d["duration_s"]), float(d["heater_safe_max_w"]), float(d["tau_heated_s"]),
                   float(d["dwell_s"]), dict(d.get("design") or {}), dict(d.get("predicted_max_c") or {}))


def local_time_constants(net: ThermalNetwork, T_c: float = 30.0) -> dict[str, float]:
    """tau_i = C_i / (sum of conductances leaving node i, incl. environment and linearised radiation)."""
    env = net.environment
    T = np.full(net.n, T_c + K0)
    b = env.boundary(net, 0.0)
    g = b.g_w_k + 4.0 * b.r_w_k4 * T ** 3
    K = np.zeros((net.n, net.n))
    for e, lk in enumerate(net.links):
        i, j = net.index(lk.a), net.index(lk.b)
        K[i, i] += net.G[e]
        K[j, j] += net.G[e]
    for e, lk in enumerate(net.rad_links):
        for nid in (lk.a, lk.b):
            i = net.index(nid)
            K[i, i] += 4.0 * net.R[e] * T[i] ** 3
    return {nid: float(net.C[i] / (K[i, i] + g[i])) for i, nid in enumerate(net.node_ids)}


def _safe_heater_max(net: ThermalNetwork, power: PowerModel, group: str, cfg: Mapping[str, Any]) -> float:
    """Largest heater power whose inflated steady state keeps every node ``limit_margin_c`` below its limit.

    Found by bisection on the nominal steady state (the battery's I^2R heating makes the rise non-linear).
    """
    loads = power.nominal_loads()
    uf = float(cfg["uncertainty_factor"])
    room = float(getattr(net.environment, "t_room_c", 22.0))
    limits = np.array([nd.limit_c for nd in net.nodes]) - float(cfg["limit_margin_c"])

    def worst(p: float) -> float:
        ss = net.steady_state(power.node_heat_w({**loads, group: p})) - K0
        return float(np.max(room + (ss - room) * uf - limits))

    pmax = float(cfg["heater_max_w"])
    if worst(0.0) > 0:
        return 0.0
    if worst(pmax) <= 0:
        return pmax
    lo, hi = 0.0, pmax
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if worst(mid) <= 0 else (lo, mid)
    return lo


def simulate_profile(net: ThermalNetwork, power: PowerModel, tcs: list[TimedTc], duration_s: float,
                     dt_s: float = 5.0) -> dict[str, float]:
    """Max temperature per node (nominal model) over the profile, from room temperature."""
    loads = power.nominal_loads()
    x = net.initial_state(getattr(net.environment, "t_room_c", net.initial_temp_c))
    tmax = x.copy()
    pending = sorted(tcs, key=lambda t: t.t_s)
    k = 0
    t = 0.0
    while t < duration_s:
        while k < len(pending) and pending[k].t_s <= t:
            a = pending[k].args
            if pending[k].command == "SET_LOAD":
                loads[a["group"]] = float(a["power_w"])
            k += 1
        x = net.step(x, dt_s, power.node_heat_w(loads), None, t)
        tmax = np.maximum(tmax, x)
        t += dt_s
    return {nid: float(v - K0) for nid, v in zip(net.node_ids, tmax)}


def design_excitation(net: ThermalNetwork, power: PowerModel, config: Mapping[str, Any] | None = None
                      ) -> ExcitationProfile:
    """Design a calibration run for ``net`` (see module docstring); ``config`` overrides :data:`DEFAULTS`."""
    cfg = {**DEFAULTS, **dict(config or {})}
    group = str(cfg["heater_group"])
    if group not in power.groups:
        raise ValueError(f"unknown heater group {group!r}")
    heated = list(power.groups[group].nodes)
    taus = local_time_constants(net)
    tau = max(taus[n] for n in heated)
    dwell = float(max(float(cfg["min_dwell_s"]), float(cfg["dwell_tau_factor"]) * tau))
    dwell = float(np.ceil(dwell / 10.0) * 10.0)
    pmax = _safe_heater_max(net, power, group, cfg)
    if pmax <= 0:
        raise ValueError("no heater power is safe with this margin")
    levels = [float(v) for v in cfg["levels"]]
    rng = np.random.default_rng(int(cfg["seed"]))
    seq: list[float] = []
    prev = 0.0
    for _ in range(int(cfg["n_steps"])):
        choices = [v for v in levels if abs(v - prev) > 1e-9]
        prev = float(rng.choice(choices))
        seq.append(prev)
    if levels[-1] not in seq:            # always visit the top level once (largest signal)
        seq[len(seq) // 2] = levels[-1]
    tcs: list[TimedTc] = []
    t = float(cfg["soak_s"])
    for frac in seq:
        tcs.append(TimedTc(t, "SET_LOAD", {"group": group, "power_w": round(frac * pmax, 3)}))
        t += dwell
    t_end_steps = t
    nominal = power.nominal_loads()
    for gi, (g, lv) in enumerate(sorted((cfg.get("secondary") or {}).items())):
        if g not in power.groups:
            raise ValueError(f"unknown load group {g!r}")
        lv = [float(v) for v in lv]
        ts = float(cfg["soak_s"]) + dwell * (0.5 + 0.25 * gi)
        j = 0
        while ts < t_end_steps - dwell / 2:
            tcs.append(TimedTc(ts, "SET_LOAD", {"group": g, "power_w": lv[j % len(lv)]}))
            j += 1
            ts += 2 * dwell
        tcs.append(TimedTc(t_end_steps, "SET_LOAD", {"group": g, "power_w": float(nominal[g])}))
    tcs.append(TimedTc(t_end_steps, "SET_LOAD", {"group": group, "power_w": 0.0}))
    duration = t_end_steps + float(cfg["cooldown_s"])
    tcs.sort(key=lambda x: (x.t_s, x.args.get("group", "")))
    pred = simulate_profile(net, power, tcs, duration)
    for nd in net.nodes:
        if pred[nd.id] > nd.limit_c - float(cfg["limit_margin_c"]) + 1e-6:
            raise ValueError(f"design would bring {nd.id} to {pred[nd.id]:.1f} degC (limit {nd.limit_c})")
    design = {k: (dict(v) if isinstance(v, Mapping) else v) for k, v in cfg.items()}
    return ExcitationProfile(tcs, duration, pmax, tau, dwell, design, pred)


def load_design_config(path: str | Path) -> dict[str, Any]:
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f) or {}
