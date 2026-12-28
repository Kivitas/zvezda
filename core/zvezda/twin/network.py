"""Lumped-parameter (RC) thermal network with an implicit, stiff-safe solver.

Model, for node i with heat capacity C_i::

    C_i dT_i/dt = P_i + q_i(t)
                  - sum_links G_ij (T_i - T_j)                 # conduction
                  - sum_rad   R_ij (T_i^4 - T_j^4)             # internal radiation
                  - g_i (T_i - T_lin,i) - r_i (T_i^4 - T_rad,i^4)  # environment (see environment.py)

Solver: backward Euler, with Newton iterations on the T^4 terms (exact Jacobian).
Backward Euler is L-stable, so it is stable for any dt (the stiff regulator/structure
pair does not limit the step) and it damps rather than rings at large dt. Its local
error is O(dt^2); at the 0.1 s physics step this is far below sensor noise.

Every solver call is *batched*: the state has shape (M, n) so the same code steps the
nominal network (M = 1) and a parameter ensemble (M > 1) used for uncertainty bands.
States are temperatures in kelvin.
"""
from __future__ import annotations

import math
import warnings
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from .environment import K0, SIGMA_SB, Environment, make_environment


@dataclass(frozen=True)
class NodeSpec:
    """One thermal node. ``pos``/``size`` are metres (for the 3D view); ``limit_c`` is the upper limit."""
    id: str
    name: str
    subsystem: str
    C_j_per_k: float
    pos: tuple[float, float, float]
    size: tuple[float, float, float]
    limit_c: float
    load_groups: tuple[str, ...] = ()
    limit_lo_c: float = -40.0
    area_m2: float = 0.0        # area exposed to the environment
    emissivity: float = 0.0     # IR emissivity of that area
    absorptivity: float = 0.0   # solar absorptivity
    sun_view: float = 0.0       # orbit: projected-area factor towards the sun
    earth_view: float = 0.0     # orbit: view factor to Earth


@dataclass(frozen=True)
class LinkSpec:
    """Conductive link a<->b, G in W/K."""
    a: str
    b: str
    g_w_per_k: float


@dataclass(frozen=True)
class RadLinkSpec:
    """Radiative coupling a<->b: flux = r * (Ta^4 - Tb^4), r = sigma * area * eps_eff (W/K^4)."""
    a: str
    b: str
    r_w_per_k4: float


@dataclass(frozen=True)
class Uncertainty:
    """1-sigma relative (log-normal) parameter uncertainties for the ensemble."""
    c_rel: float = 0.10       # heat capacities, per node
    g_rel: float = 0.15       # conductive links, per link
    rad_rel: float = 0.10     # internal radiative couplings, per link
    env_rel: float = 0.10     # environment coupling (h*A, eps*A) and absorbed flux, per node
    power_rel: float = 0.05   # dissipated power, per node


@dataclass
class _Params:
    """Batched solver parameters, leading dimension M (ensemble members)."""
    C: np.ndarray           # (M, n)
    K: np.ndarray           # (M, n, n) conductive Laplacian
    R: np.ndarray           # (M, nr)
    q_scale: np.ndarray     # (M, n)
    sink_scale: np.ndarray  # (M, n)
    p_scale: np.ndarray     # (M, n)

    @property
    def m(self) -> int:
        return self.C.shape[0]


@dataclass
class ThermalNetwork:
    """Lumped RC thermal network. Build with :meth:`from_yaml` or :meth:`from_dict`."""
    nodes: list[NodeSpec]
    links: list[LinkSpec] = field(default_factory=list)
    rad_links: list[RadLinkSpec] = field(default_factory=list)
    environment: Environment | None = None
    uncertainty: Uncertainty = field(default_factory=Uncertainty)
    initial_temp_c: float = 20.0
    name: str = ""
    config: dict[str, Any] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        self.node_ids: list[str] = [n.id for n in self.nodes]
        if len(set(self.node_ids)) != len(self.node_ids):
            raise ValueError("duplicate node ids")
        self._idx = {nid: i for i, nid in enumerate(self.node_ids)}
        n = len(self.nodes)
        self.C = np.array([nd.C_j_per_k for nd in self.nodes], dtype=float)
        if np.any(self.C <= 0):
            raise ValueError("all heat capacities must be > 0")
        self.area_m2 = np.array([nd.area_m2 for nd in self.nodes], dtype=float)
        self.emissivity = np.array([nd.emissivity for nd in self.nodes], dtype=float)
        self.absorptivity = np.array([nd.absorptivity for nd in self.nodes], dtype=float)
        self.sun_view = np.array([nd.sun_view for nd in self.nodes], dtype=float)
        self.earth_view = np.array([nd.earth_view for nd in self.nodes], dtype=float)
        # incidence matrices (+1 at a, -1 at b)
        self._Bc = np.zeros((len(self.links), n))
        for e, lk in enumerate(self.links):
            self._Bc[e, self.index(lk.a)] += 1.0
            self._Bc[e, self.index(lk.b)] -= 1.0
        self.G = np.array([lk.g_w_per_k for lk in self.links], dtype=float)
        self._Br = np.zeros((len(self.rad_links), n))
        for e, lk in enumerate(self.rad_links):
            self._Br[e, self.index(lk.a)] += 1.0
            self._Br[e, self.index(lk.b)] -= 1.0
        self.R = np.array([lk.r_w_per_k4 for lk in self.rad_links], dtype=float)
        self._nominal = self._make_params(np.ones((1, n)), np.ones((1, len(self.links))),
                                          np.ones((1, len(self.rad_links))), np.ones((1, n)),
                                          np.ones((1, n)), np.ones((1, n)))

    # ------------------------------------------------------------------ construction
    @classmethod
    def from_yaml(cls, path: str | Path) -> ThermalNetwork:
        """Load a network (nodes, links, environment, uncertainty) from a YAML file."""
        with open(path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        return cls.from_dict(cfg)

    @classmethod
    def from_dict(cls, cfg: Mapping[str, Any]) -> ThermalNetwork:
        """Build from an already-parsed config mapping (same schema as the YAML)."""
        groups_by_node: dict[str, list[str]] = {}
        for gid, g in ((cfg.get("power") or {}).get("groups") or {}).items():
            for nid in _group_node_fractions(g):
                groups_by_node.setdefault(nid, []).append(gid)
        nodes = []
        for nd in cfg["nodes"]:
            surf = nd.get("surface") or {}
            nodes.append(NodeSpec(
                id=str(nd["id"]),
                name=str(nd.get("name", nd["id"])),
                subsystem=str(nd.get("subsystem", "thermal")),
                C_j_per_k=float(nd["C_j_per_k"]),
                pos=tuple(float(v) for v in nd.get("pos", (0.0, 0.0, 0.0))),  # type: ignore[arg-type]
                size=tuple(float(v) for v in nd.get("size", (0.05, 0.05, 0.01))),  # type: ignore[arg-type]
                limit_c=float(nd.get("limit_c", 85.0)),
                load_groups=tuple(groups_by_node.get(str(nd["id"]), ())),
                limit_lo_c=float(nd.get("limit_lo_c", -40.0)),
                area_m2=float(surf.get("area_m2", 0.0)),
                emissivity=float(surf.get("emissivity", 0.0)),
                absorptivity=float(surf.get("absorptivity", 0.0)),
                sun_view=float(surf.get("sun_view", 0.0)),
                earth_view=float(surf.get("earth_view", 0.0)),
            ))
        links = [LinkSpec(str(lk["a"]), str(lk["b"]), float(lk["G_w_per_k"])) for lk in cfg.get("links") or []]
        rad = []
        for lk in cfg.get("radiative") or []:
            if "r_w_per_k4" in lk:
                r = float(lk["r_w_per_k4"])
            else:
                r = SIGMA_SB * float(lk["area_m2"]) * float(lk["eps_eff"])
            rad.append(RadLinkSpec(str(lk["a"]), str(lk["b"]), r))
        unc = Uncertainty(**(cfg.get("uncertainty") or {}))
        env = make_environment(cfg.get("environment")) if cfg.get("environment") else None
        return cls(nodes=nodes, links=links, rad_links=rad, environment=env, uncertainty=unc,
                   initial_temp_c=float(cfg.get("initial_temp_c", 20.0)), name=str(cfg.get("name", "")),
                   config=dict(cfg))

    # ------------------------------------------------------------------ helpers
    def index(self, node_id: str) -> int:
        """Index of a node id in the state vector."""
        try:
            return self._idx[node_id]
        except KeyError:
            raise KeyError(f"unknown thermal node {node_id!r}") from None

    @property
    def n(self) -> int:
        """Number of nodes."""
        return len(self.nodes)

    def node(self, node_id: str) -> NodeSpec:
        """NodeSpec by id."""
        return self.nodes[self.index(node_id)]

    def initial_state(self, T0_c: float | Mapping[str, float] | None = None) -> np.ndarray:
        """State vector (kelvin), uniform ``T0_c`` or per-node mapping (missing -> initial_temp_c)."""
        base = self.initial_temp_c if T0_c is None or isinstance(T0_c, Mapping) else float(T0_c)
        if not math.isfinite(base) or base <= -K0:
            raise ValueError(f"T0_c must be finite and > {-K0}, got {base!r}")
        x = np.full(self.n, base + K0)
        if isinstance(T0_c, Mapping):
            for nid, v in T0_c.items():
                vf = float(v)
                if not math.isfinite(vf) or vf <= -K0:
                    raise ValueError(f"T0_c[{nid!r}] must be finite and > {-K0}, got {v!r}")
                x[self.index(nid)] = vf + K0
        return x

    def temps_c(self, state: np.ndarray) -> dict[str, float]:
        """Node temperatures in degC from a state (n,) or the first member of (M, n)."""
        s = np.asarray(state)
        if s.ndim == 2:
            s = s[0]
        return {nid: float(t - K0) for nid, t in zip(self.node_ids, s)}

    def power_vector(self, node_power_w: Mapping[str, float] | np.ndarray | None) -> np.ndarray:
        """Convert a node->W mapping into a vector (unknown node ids raise KeyError)."""
        if node_power_w is None:
            return np.zeros(self.n)
        if isinstance(node_power_w, np.ndarray):
            return node_power_w.astype(float)
        p = np.zeros(self.n)
        for nid, w in node_power_w.items():
            p[self.index(nid)] += float(w)
        return p

    def _env(self, env: Environment | None) -> Environment:
        e = env if env is not None else self.environment
        if e is None:
            raise ValueError("no environment given and none configured")
        return e

    # ------------------------------------------------------------------ parameters
    def _make_params(self, fc, fg, fr, fq, fs, fp) -> _Params:
        C = self.C[None, :] * fc
        G = self.G[None, :] * fg                                     # (M, nl)
        # K = Bc^T diag(G) Bc
        K = np.einsum("en,me,ek->mnk", self._Bc, G, self._Bc) if len(self.links) else \
            np.zeros((C.shape[0], self.n, self.n))
        R = self.R[None, :] * fr
        return _Params(C=C, K=K, R=R, q_scale=fq, sink_scale=fs, p_scale=fp)

    def ensemble_params(self, members: int, rng: np.random.Generator, include_nominal: bool = True) -> _Params:
        """Perturbed parameter sets (log-normal, see :class:`Uncertainty`). Member 0 nominal if asked."""
        u = self.uncertainty
        n, nl, nr = self.n, len(self.links), len(self.rad_links)

        def ln(sig: float, shape: tuple[int, ...]) -> np.ndarray:
            return np.exp(sig * rng.standard_normal(shape) - 0.5 * sig * sig)

        m = members
        fc, fg, fr = ln(u.c_rel, (m, n)), ln(u.g_rel, (m, nl)), ln(u.rad_rel, (m, nr))
        fe = ln(u.env_rel, (m, n))
        fp = ln(u.power_rel, (m, n))
        if include_nominal:
            fc[0], fg[0], fr[0], fe[0], fp[0] = 1.0, 1.0, 1.0, 1.0, 1.0
        return self._make_params(fc, fg, fr, fe, fe, fp)

    # ------------------------------------------------------------------ physics
    def net_heat_w(self, state: np.ndarray, node_power_w: Mapping[str, float] | np.ndarray | None,
                   env: Environment | None, t_s: float) -> np.ndarray:
        """Net heat flow into each node (W) = C dT/dt at ``state`` (nominal parameters)."""
        T = np.asarray(state, dtype=float)
        b = self._env(env).boundary(self, t_s)
        P = self.power_vector(node_power_w)
        T4 = T ** 4
        out = P + b.q_w - self._nominal.K[0] @ T - b.g_w_k * (T - b.t_lin_k) - b.r_w_k4 * (T4 - b.t_rad_k ** 4)
        if len(self.rad_links):
            out -= (self.R * (self._Br @ T4)) @ self._Br
        return out

    def environment_loss_w(self, state: np.ndarray, env: Environment | None, t_s: float) -> float:
        """Total heat leaving the network into the environment sinks (W); absorbed flux q is not included."""
        T = np.asarray(state, dtype=float)
        b = self._env(env).boundary(self, t_s)
        return float(np.sum(b.g_w_k * (T - b.t_lin_k) + b.r_w_k4 * (T ** 4 - b.t_rad_k ** 4)))

    def _solve_be(self, T0: np.ndarray, dt: float, P: np.ndarray, env: Environment, t_end: float,
                  prm: _Params, tol: float = 1e-7, max_iter: int = 12, _depth: int = 0) -> np.ndarray:
        """One backward-Euler step for a batch. T0 (M, n), P (n,) or (M, n). Returns (M, n)."""
        b = env.boundary(self, t_end)
        g = b.g_w_k * prm.sink_scale
        r = b.r_w_k4 * prm.sink_scale
        Cdt = prm.C / dt
        diag0 = Cdt + g
        rhs0 = Cdt * T0 + P * prm.p_scale + b.q_w * prm.q_scale + g * b.t_lin_k + r * b.t_rad_k ** 4
        K = prm.K
        _m, n = T0.shape
        eye_idx = np.arange(n)
        has_rad = bool(np.any(r)) or bool(len(self.rad_links) and np.any(prm.R))
        T = T0.copy()
        ok = True
        converged = not has_rad
        for _ in range(max_iter if has_rad else 1):
            with np.errstate(over="ignore", invalid="ignore"):
                T3 = T ** 3
                T4 = T3 * T
                F = diag0 * T + np.einsum("mij,mj->mi", K, T) + r * T4 - rhs0
                J = K.copy()
                J[:, eye_idx, eye_idx] += diag0 + 4.0 * r * T3
                if len(self.rad_links):
                    f = prm.R * (T4 @ self._Br.T)                          # (M, nr)
                    F += f @ self._Br
                    A = prm.R[:, :, None] * self._Br[None, :, :] * (4.0 * T3)[:, None, :]  # (M, nr, n)
                    J += np.matmul(self._Br.T[None, :, :], A)
            if not (np.all(np.isfinite(F)) and np.all(np.isfinite(J))):
                ok = False
                break
            try:
                dT = np.linalg.solve(J, F[:, :, None])[:, :, 0]
            except np.linalg.LinAlgError:
                ok = False
                break
            if not np.all(np.isfinite(dT)):
                ok = False
                break
            T_next = np.maximum(T - dT, 1.0)
            if not np.all(np.isfinite(T_next)):
                ok = False
                break
            T = T_next
            if float(np.max(np.abs(dT))) < tol:
                converged = True
                break
        if not ok or not np.all(np.isfinite(T)):
            if _depth < 8:
                t_mid = t_end - 0.5 * dt
                T_mid = self._solve_be(T0, 0.5 * dt, P, env, t_mid, prm, tol=tol, max_iter=max_iter,
                                       _depth=_depth + 1)
                return self._solve_be(T_mid, 0.5 * dt, P, env, t_end, prm, tol=tol, max_iter=max_iter,
                                      _depth=_depth + 1)
            warnings.warn(
                f"_solve_be produced non-finite temperatures at t_end={t_end:.3f}s "
                f"(dt={dt:.3e}s); keeping T0",
                RuntimeWarning,
                stacklevel=2,
            )
            return T0.copy()
        if has_rad and not converged and _depth == 0:
            warnings.warn(
                f"_solve_be did not converge in {max_iter} iterations at t_end={t_end:.3f}s (dt={dt:.3e}s)",
                RuntimeWarning,
                stacklevel=2,
            )
        return T

    def step(self, state: np.ndarray, dt_s: float, node_power_w: Mapping[str, float] | np.ndarray | None,
             env: Environment | None, t_s: float) -> np.ndarray:
        """Advance ``state`` (kelvin, shape (n,)) from ``t_s`` to ``t_s + dt_s`` (backward Euler).

        ``node_power_w`` is the dissipation per node (W), held over the step. The
        environment boundary is evaluated at the end of the step. Stable for any dt.
        """
        if dt_s <= 0:
            return np.array(state, dtype=float, copy=True)
        P = self.power_vector(node_power_w)
        T0 = np.asarray(state, dtype=float)[None, :]
        return self._solve_be(T0, float(dt_s), P, self._env(env), t_s + dt_s, self._nominal)[0]

    def step_batch(self, states: np.ndarray, dt_s: float, P: np.ndarray, env: Environment | None,
                   t_s: float, params: _Params) -> np.ndarray:
        """Batched step for ensembles: ``states`` (M, n) kelvin, ``P`` (n,) W, ``params`` from ensemble_params."""
        if dt_s <= 0:
            return np.array(states, dtype=float, copy=True)
        return self._solve_be(np.asarray(states, dtype=float), float(dt_s), P, self._env(env), t_s + dt_s, params)

    def steady_state(self, node_power_w: Mapping[str, float] | np.ndarray | None, env: Environment | None = None,
                     t_s: float = 0.0, state: np.ndarray | None = None) -> np.ndarray:
        """Steady state for a time-frozen environment (backward Euler with a huge dt == Newton)."""
        x = self.initial_state() if state is None else np.asarray(state, dtype=float)
        e = self._env(env)
        for _ in range(50):
            x_new = self._solve_be(x[None, :], 1e9, self.power_vector(node_power_w), e, t_s, self._nominal,
                                   tol=1e-10, max_iter=50)[0]
            if np.max(np.abs(x_new - x)) < 1e-9:
                return x_new
            x = x_new
        return x

    # ------------------------------------------------------------------ forecast
    def forecast_ensemble(self, state: np.ndarray, horizons_s: list[float],
                          node_power_w: Mapping[str, float] | np.ndarray | None, env: Environment | None,
                          t_s: float, ensemble: int = 32, seed: int = 0, dt_s: float | None = None,
                          rng: np.random.Generator | None = None) -> dict[float, np.ndarray]:
        """Run a perturbed-parameter ensemble; returns {horizon: member temps (M, n) in kelvin}.

        Loads are held constant over the horizon. Member 0 is the nominal model.
        """
        hs = sorted(float(h) for h in horizons_s)
        if not hs:
            return {}
        rng = rng if rng is not None else np.random.default_rng(seed)
        prm = self.ensemble_params(max(2, int(ensemble)), rng, include_nominal=True)
        x = np.asarray(state, dtype=float)
        if x.ndim == 2 and x.shape[0] == prm.m:
            X = x.copy()
        else:
            X = np.tile(x if x.ndim == 1 else x[0], (prm.m, 1))
        P = self.power_vector(node_power_w)
        e = self._env(env)
        h_max = hs[-1]
        step = float(dt_s) if dt_s else float(min(10.0, max(0.1, h_max / 30.0)))
        out: dict[float, np.ndarray] = {}
        t, k = 0.0, 0
        if hs[0] <= 0.0:
            while k < len(hs) and hs[k] <= 0.0:
                out[hs[k]] = X.copy()
                k += 1
        while k < len(hs):
            dt = min(step, hs[k] - t)
            X = self._solve_be(X, dt, P, e, t_s + t + dt, prm)
            t += dt
            while k < len(hs) and t >= hs[k] - 1e-9:
                out[hs[k]] = X.copy()
                k += 1
        return out

    def forecast(self, state: np.ndarray, horizon_s: float, node_power_w: Mapping[str, float] | np.ndarray | None,
                 env: Environment | None, t_s: float, ensemble: int = 32, seed: int = 0,
                 dt_s: float | None = None, rng: np.random.Generator | None = None
                 ) -> dict[str, tuple[float, float, float]]:
        """Forecast ``horizon_s`` ahead: {node: (mean, lo90, hi90)} in degC from a seeded parameter ensemble.

        lo90/hi90 are the 5th/95th ensemble percentiles (widened if needed to contain the mean).
        """
        X = self.forecast_ensemble(state, [horizon_s], node_power_w, env, t_s, ensemble=ensemble, seed=seed,
                                   dt_s=dt_s, rng=rng)[float(horizon_s)] - K0
        return summarize_ensemble(self.node_ids, X)

    # ------------------------------------------------------------------ export
    def model_dict(self, power: Any | None = None) -> dict[str, Any]:
        """The ``GET /api/model`` payload: nodes, links, load_groups (needs a PowerModel for groups)."""
        links = [{"a": lk.a, "b": lk.b} for lk in self.links]
        links += [{"a": lk.a, "b": lk.b, "kind": "radiative"} for lk in self.rad_links]
        groups = []
        if power is not None:
            groups = [{"id": g.id, "nodes": list(g.nodes), "nominal_w": g.nominal_w} for g in power.groups.values()]
        return {
            "nodes": [{"id": nd.id, "name": nd.name, "subsystem": nd.subsystem, "pos": list(nd.pos),
                       "size": list(nd.size), "limit_c": nd.limit_c} for nd in self.nodes],
            "links": links,
            "load_groups": groups,
        }


def summarize_ensemble(node_ids: list[str], X_c: np.ndarray) -> dict[str, tuple[float, float, float]]:
    """Ensemble (M, n) in degC -> {node: (mean, p5, p95)} with the band forced to contain the mean."""
    mean = X_c.mean(axis=0)
    lo, hi = np.percentile(X_c, [5.0, 95.0], axis=0)
    lo = np.minimum(lo, mean)
    hi = np.maximum(hi, mean)
    return {nid: (float(mean[i]), float(lo[i]), float(hi[i])) for i, nid in enumerate(node_ids)}


def _group_node_fractions(g: Mapping[str, Any]) -> dict[str, float]:
    """Normalise a load group's ``nodes`` (list or {node: weight}) to fractions summing to 1."""
    nodes = g.get("nodes") or {}
    if isinstance(nodes, (list, tuple)):
        nodes = {str(nid): 1.0 for nid in nodes}
    total = float(sum(float(w) for w in nodes.values()))
    if total <= 0:
        return {}
    return {str(nid): float(w) / total for nid, w in nodes.items()}
