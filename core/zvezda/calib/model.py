"""Parameterised, batched forward model of the lab RC network for least-squares calibration.

It integrates exactly the equations of :class:`zvezda.twin.ThermalNetwork` with the
:class:`~zvezda.twin.LabEnvironment` (conduction, convection ``h*A``, mount conductance, radiation
to the room, internal radiative links), using the network's own incidence matrices and base values,
but for M parameter sets at once (the Jacobian columns of one fit iteration are one batched run).

Integration: backward Euler with the T^4 terms linearised about a fixed per-node reference
temperature (the run's mean measured temperature); the small second-order remainder of T^4 is
taken explicitly from the previous step. The step matrix is then constant, so it is inverted once
per parameter set and every step is a batched mat-vec. ``tests/test_calib_fit.py`` checks it against
``ThermalNetwork.step`` (difference << sensor noise). The calibrated result is always re-evaluated
with the real ``ThermalNetwork`` built from the overlay (see :mod:`zvezda.calib.fit`).

Parameters (``theta``): log scale factors on base values (``C:<node>``, ``G:<a>-<b>``,
``A:<node>`` = exposed area, i.e. per-node ``h*A`` and ``eps*A`` together, ``M:<node>`` = mount
conductance, ``R:<a>-<b>`` = internal radiative coupling) and additive offsets in degC
(``bias:<node>`` probe bias, ``room`` room-temperature offset).
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

import numpy as np

from zvezda.twin import LabEnvironment, ThermalNetwork
from zvezda.twin.environment import K0, SIGMA_SB

from .data import RunData

#: Parameter families and which ``Uncertainty`` field (or fixed value) gives their prior sigma.
FAMILIES = ("C", "G", "A", "M", "R", "bias", "room")
DEFAULT_PRIOR_SIGMA = {"M": 0.5, "bias": 0.3, "room": 1.0}
DEFAULT_FIT = {"C": True, "G": True, "A": True, "M": True, "R": True, "bias": True, "room": False}


@dataclass(frozen=True)
class Param:
    """One fitted parameter. ``log`` parameters are scale factors exp(theta) on ``base``."""
    name: str
    family: str
    index: int            # node / link / rad-link index the parameter applies to (-1 for room)
    base: float           # base (config) value in physical units; 0 for additive offsets
    prior_sigma: float    # 1-sigma prior (log units for log params, degC for offsets)
    lower: float
    upper: float

    @property
    def log(self) -> bool:
        return self.family not in ("bias", "room")


def _link_name(a: str, b: str) -> str:
    return f"{a}-{b}"


class LabModel:
    """Batched forward model (see module docstring)."""

    def __init__(self, net: ThermalNetwork, *, fit: Mapping[str, bool] | None = None,
                 prior_sigma: Mapping[str, float] | None = None, log_bound: float = float(np.log(3.0)),
                 bias_bound_c: float = 2.0, probed: list[str] | None = None) -> None:
        env = net.environment
        if not isinstance(env, LabEnvironment):
            raise TypeError("calibration needs a lab environment (environment.type: lab)")
        self.net = net
        self.env = env
        n = net.n
        self.n = n
        self.C0 = net.C.copy()
        self.G0 = net.G.copy()
        self.R0 = net.R.copy()
        self.Bc = net._Bc.copy()
        self.Br = net._Br.copy()
        self.area0 = net.area_m2.copy()
        self.eps = net.emissivity.copy()
        self.mount0 = np.zeros(n)
        for nid, g in env.mounts.items():
            self.mount0[net.index(nid)] += float(g)
        self.h = float(env.h_w_m2k)
        self.radiation = bool(env.radiation)
        self.t_mount_offset = float(env.t_mount_c - env.t_room_c)   # mount sink follows the room
        u = net.uncertainty
        sig = {"C": u.c_rel, "G": u.g_rel, "A": u.env_rel, "R": u.rad_rel, **DEFAULT_PRIOR_SIGMA}
        sig.update(dict(prior_sigma or {}))
        use = {**DEFAULT_FIT, **dict(fit or {})}
        probed_set = set(net.node_ids if probed is None else probed)
        params: list[Param] = []

        def add(name: str, fam: str, idx: int, base: float) -> None:
            if not use.get(fam, False):
                return
            s = float(sig[fam])
            if fam in ("bias", "room"):
                lo, hi = (-bias_bound_c, bias_bound_c) if fam == "bias" else (-5.0, 5.0)
            else:
                lo, hi = -log_bound, log_bound
            params.append(Param(name, fam, idx, float(base), s, lo, hi))

        for i, nd in enumerate(net.nodes):
            add(f"C:{nd.id}", "C", i, self.C0[i])
        for e, lk in enumerate(net.links):
            add(f"G:{_link_name(lk.a, lk.b)}", "G", e, self.G0[e])
        for i, nd in enumerate(net.nodes):
            if self.area0[i] > 0:
                add(f"A:{nd.id}", "A", i, self.area0[i])
        for i, nd in enumerate(net.nodes):
            if self.mount0[i] > 0:
                add(f"M:{nd.id}", "M", i, self.mount0[i])
        for e, lk in enumerate(net.rad_links):
            add(f"R:{_link_name(lk.a, lk.b)}", "R", e, self.R0[e])
        for i, nd in enumerate(net.nodes):
            if nd.id in probed_set:
                add(f"bias:{nd.id}", "bias", i, 0.0)
        add("room", "room", -1, 0.0)
        self.params = params
        self.names = [p.name for p in params]

    # ------------------------------------------------------------------ parameters
    @property
    def p(self) -> int:
        return len(self.params)

    def bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return (np.array([p.lower for p in self.params]), np.array([p.upper for p in self.params]))

    def prior_sigma(self) -> np.ndarray:
        return np.array([p.prior_sigma for p in self.params])

    def physical(self, theta: np.ndarray) -> dict[str, np.ndarray]:
        """Physical arrays for a batch ``theta`` (M, p): C, G, R, area, mount (each (M, .)), bias (M, n), room (M,)."""
        th = np.atleast_2d(np.asarray(theta, dtype=float))
        m = th.shape[0]
        out = {"C": np.tile(self.C0, (m, 1)), "G": np.tile(self.G0, (m, 1)), "R": np.tile(self.R0, (m, 1)),
               "A": np.tile(self.area0, (m, 1)), "M": np.tile(self.mount0, (m, 1)),
               "bias": np.zeros((m, self.n)), "room": np.zeros(m)}
        for j, prm in enumerate(self.params):
            if prm.family == "room":
                out["room"] = out["room"] + th[:, j]
            elif prm.family == "bias":
                out["bias"][:, prm.index] += th[:, j]
            else:
                out[prm.family][:, prm.index] = prm.base * np.exp(th[:, j])
        return out

    # ------------------------------------------------------------------ simulation
    def simulate(self, theta: np.ndarray, run: RunData, heat_w: np.ndarray,
                 T0_c: np.ndarray | None = None, init: str = "measured") -> np.ndarray:
        """Predicted probe readings (M, N, n) in degC (model temperature + probe bias).

        ``heat_w`` (N, n) is the dissipation acting over step k-1 -> k. The initial state is the
        first reading of each node minus its fitted bias (``T0_c`` overrides the readings), or with
        ``init="room"`` (run started from a cold soak) every node at the (offset) room temperature.
        """
        ph = self.physical(theta)
        m = ph["C"].shape[0]
        n = self.n
        dt = float(run.dt_s)
        meas0 = run.initial_temps_c() if T0_c is None else np.asarray(T0_c, dtype=float)
        if init == "room":
            T = np.tile(np.full(n, float(run.room_c[0])), (m, 1)) + ph["room"][:, None] + K0
        elif init == "measured":
            T = (meas0[None, :] - ph["bias"]) + K0                                 # (M, n)
        else:
            raise ValueError("init must be 'measured' or 'room'")
        with np.errstate(invalid="ignore"):
            tref_c = np.nanmean(run.meas_c, axis=0)
        tref = np.where(np.isfinite(tref_c), tref_c, float(np.mean(run.room_c))) + K0
        t3 = 4.0 * tref ** 3
        K = np.einsum("en,me,ek->mnk", self.Bc, ph["G"], self.Bc)
        g_conv = self.h * ph["A"]
        g = g_conv + ph["M"]                                                       # (M, n)
        r = SIGMA_SB * self.eps[None, :] * ph["A"] if self.radiation else np.zeros((m, n))
        A = K.copy()
        idx = np.arange(n)
        A[:, idx, idx] += ph["C"] / dt + g + r * t3
        if len(self.R0):
            # internal radiation  f = Br^T (R * (Br T^4)), linear part Br^T diag(R) Br diag(4 Tref^3)
            L = np.einsum("en,me,ek->mnk", self.Br, ph["R"], self.Br)              # (M, n, n)
            A += L * t3[None, None, :]
        else:
            L = None
        Ainv = np.linalg.inv(A)
        Cdt = ph["C"] / dt
        room_k = run.room_c[None, :] + ph["room"][:, None] + K0                    # (M, N)
        out = np.empty((m, run.n_steps, n))
        out[:, 0, :] = T - K0
        for k in range(1, run.n_steps):
            tr = room_k[:, k][:, None]                                             # (M, 1)
            tm = tr + self.t_mount_offset
            T4 = T * T * T * T
            rhs = Cdt * T + heat_w[k][None, :] + g_conv * tr + ph["M"] * tm
            rhs += r * (tr ** 4 - (T4 - t3 * T))
            if L is not None:
                rhs -= np.einsum("mij,mj->mi", L, T4 - t3 * T)
            T = np.einsum("mij,mj->mi", Ainv, rhs)
            out[:, k, :] = T - K0
        return out + ph["bias"][:, None, :]

    # ------------------------------------------------------------------ config
    def overrides(self, theta: np.ndarray, digits: int = 6) -> dict[str, Any]:
        """Config overrides (absolute physical values) for one parameter vector."""
        ph = self.physical(np.asarray(theta)[None, :])

        def rnd(v: float) -> float:
            return float(f"{float(v):.{digits}g}")

        fams = {p.family for p in self.params}
        nodes: dict[str, Any] = {}
        for i, nd in enumerate(self.net.nodes):
            d: dict[str, Any] = {}
            if "C" in fams:
                d["C_j_per_k"] = rnd(ph["C"][0, i])
            if "A" in fams and self.area0[i] > 0:
                d["surface"] = {"area_m2": rnd(ph["A"][0, i])}
            if d:
                nodes[nd.id] = d
        out: dict[str, Any] = {"nodes": nodes}
        if "G" in fams:
            out["links"] = [{"a": lk.a, "b": lk.b, "G_w_per_k": rnd(ph["G"][0, e])}
                            for e, lk in enumerate(self.net.links)]
        if "R" in fams and len(self.R0):
            out["radiative"] = [{"a": lk.a, "b": lk.b, "r_w_per_k4": rnd(ph["R"][0, e])}
                                for e, lk in enumerate(self.net.rad_links)]
        env: dict[str, Any] = {}
        if "M" in fams:
            env["mounts"] = {nd.id: rnd(ph["M"][0, i]) for i, nd in enumerate(self.net.nodes)
                             if self.mount0[i] > 0}
        if "room" in fams:
            env["t_room_c"] = rnd(self.env.t_room_c + ph["room"][0])
        if env:
            out["environment"] = env
        return out
