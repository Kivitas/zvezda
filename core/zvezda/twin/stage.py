"""TwinStage: runs the thermal/power twin on the message stream.

Inputs (all other envelope types are ignored):

* ``LoadCommand``   -- updates the commanded load of a group, but only from the sources in
  ``load_sources`` (default ``onboard.supervisor``: the supervisor is the only authority over
  loads and echoes what it actually applied; requests it blocked or clamped never reach the
  plant, so the twin must not apply them either). ``load_sources=None`` accepts every source.
  The twin only knows commanded loads; hidden faults (parasitic loads) are deliberately
  invisible to it.
* ``ThermalReading`` -- produces a ``Residual`` on channel ``thermal.<node>`` for the node's
  primary probe (``primary_source``, default ``sim.probe.<node>``) and on
  ``thermal.<node>@<short_source>`` for any other source (e.g. ``thermal.battery@ir_array``),
  see :mod:`zvezda.twin.channels`. Only the primary probe initialises / nudges the state.
* ``PowerReading``  -- produces a ``Residual`` on channel ``power.<channel>`` =
  measured ``power_w`` minus the commanded power for that load group.

Time: the twin advances on a fixed 100 ms grid anchored at the first consumed envelope
and only from message time (``t_aligned_us``). On each step it emits one
``TwinPrediction`` (now-cast, ``horizon_s = 0``) per node, every ``decimation`` steps.
Gaps longer than ``max_fine_gap_s`` are crossed with larger implicit steps (stable) and
without emitting the intermediate predictions.

Uncertainty: the nominal model runs together with a seeded parameter ensemble (see
``Uncertainty`` in network.py). ``sigma_model = sqrt(std_ensemble^2 + floor^2)``; the
prediction band is ``nominal +- 1.645 * sigma_model``; residual ``sigma =
sqrt(sigma_model^2 + sensor_sigma^2)`` and ``whitened = value / sigma`` (proper AR(1)
whitening is the anomaly engine's job; it works on ``value``, because ``sigma`` follows the
ensemble spread, which changes over an orbit and is no estimate of the actual residual scatter).
``source_sigma_c`` gives the sensor sigma of secondary sources by short source name.

Assimilation (design choice): the twin is **open loop**. The only use of measurements
is a one-time *initial alignment*: the first reading of each node seen within
``init_window_s`` of the start sets that node's temperature (in all ensemble members),
and nodes without any reading yet are set to the mean of those initial readings.
After that, measurements never move the state unless ``assim_gain_per_s > 0`` is set,
which enables a slow constant-gain nudge ``T += min(1, k*dt) * (meas - T)`` per reading.
Any such gain absorbs a slow fault (a parasitic load gives a residual that settles at a
fraction ``~1/(1 + k*tau_node)`` of the open-loop residual), so the default is 0 and the
recommended maximum is ~1/3600 s^-1 (time constant >= 1 h, far slower than node time
constants of minutes). With gain 0, a hidden parasitic load produces a residual that
grows with the node's step response and is never absorbed.
"""
from __future__ import annotations

import math
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from ..messages import (
    Envelope,
    LoadCommand,
    PowerReading,
    Residual,
    SourceKind,
    Stage,
    ThermalReading,
    TwinPrediction,
)
from .channels import PRIMARY_SOURCE_FMT, is_primary, short_source, thermal_channel
from .environment import K0, Environment
from .network import ThermalNetwork, summarize_ensemble
from .power import PowerModel

Z90 = 1.6448536269514722


class TwinStage(Stage):
    """Digital-twin processing stage (see module docstring)."""

    def __init__(
        self,
        net: ThermalNetwork,
        power: PowerModel,
        env: Environment | None = None,
        *,
        step_s: float = 0.1,
        decimation: int = 1,
        sensor_sigma_c: float = 0.25,
        power_sigma_w: float = 0.05,
        model_sigma_floor_c: float = 0.05,
        ensemble: int = 16,
        seed: int = 0,
        assim_gain_per_s: float = 0.0,
        init_from_measurement: bool = True,
        init_window_s: float = 30.0,
        initial_loads: Mapping[str, float] | None = None,
        T0_c: float | Mapping[str, float] | None = None,
        source_id: str = "ground.twin",
        max_fine_gap_s: float = 60.0,
        coarse_step_s: float = 5.0,
        load_sources: Iterable[str] | None = ("onboard.supervisor",),
        primary_source: str | None = PRIMARY_SOURCE_FMT,
        source_sigma_c: Mapping[str, float] | None = None,
    ) -> None:
        self.net = net
        self.power = power
        self.env = env if env is not None else net.environment
        if self.env is None:
            raise ValueError("TwinStage needs an environment")
        self.step_us = round(step_s * 1e6)
        if self.step_us <= 0:
            raise ValueError("step_s must be > 0")
        self.decimation = max(1, int(decimation))
        self.sensor_sigma_c = float(sensor_sigma_c)
        self.power_sigma_w = float(power_sigma_w)
        self.model_sigma_floor_c = float(model_sigma_floor_c)
        self.ensemble = max(0, int(ensemble))
        self.seed = int(seed)
        self.assim_gain_per_s = float(assim_gain_per_s)
        self.init_from_measurement = bool(init_from_measurement)
        self.init_window_us = int(init_window_s * 1e6)
        self._initial_loads = dict(power.nominal_loads() if initial_loads is None else initial_loads)
        self._T0_c = T0_c
        self.source_id = source_id
        self.max_fine_gap_us = int(max_fine_gap_s * 1e6)
        self.coarse_step_us = max(self.step_us, int(coarse_step_s * 1e6))
        self.load_sources = None if load_sources is None else frozenset(str(x) for x in load_sources)
        self.primary_source = primary_source
        self.source_sigma_c = {str(k): float(v) for k, v in (source_sigma_c or {}).items()}
        self.reset()

    @classmethod
    def from_yaml(cls, path: str | Path, **overrides: Any) -> TwinStage:
        """Build network, power model and environment from one config; ``twin:`` section gives defaults."""
        with open(path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        net = ThermalNetwork.from_dict(cfg)
        power = PowerModel.from_dict(cfg)
        kw = dict(cfg.get("twin") or {})
        kw.update(overrides)
        return cls(net, power, **kw)

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        """Back to the initial state (same seed -> identical output)."""
        rng = np.random.default_rng(self.seed)
        self._params = self.net.ensemble_params(1 + self.ensemble, rng, include_nominal=True)
        self._X = np.tile(self.net.initial_state(self._T0_c), (1 + self.ensemble, 1))
        self.loads: dict[str, float] = dict(self._initial_loads)
        self._P = self._power_vec()
        self.t_us: int | None = None
        self._t_start_us: int | None = None
        self._steps = 0
        self._seq = 0
        self._seen: set[str] = set()
        self._init_vals: dict[str, float] = {}
        self._last_meas_us: dict[str, int] = {}
        self._sigma_model = np.full(self.net.n, self.model_sigma_floor_c)

    def _power_vec(self) -> np.ndarray:
        return self.net.power_vector(self.power.node_heat_w(self.loads))

    @property
    def t_s(self) -> float:
        """Twin time in seconds (0 before the first message)."""
        return 0.0 if self.t_us is None else self.t_us / 1e6

    def temps_c(self) -> dict[str, float]:
        """Nominal now-cast temperatures (degC)."""
        return self.net.temps_c(self._X[0])

    def sigma_model_c(self) -> dict[str, float]:
        """Current 1-sigma model uncertainty per node (degC)."""
        return {nid: float(s) for nid, s in zip(self.net.node_ids, self._sigma_model)}

    def forecast(self, horizon_s: float, ensemble: int = 32, seed: int | None = None
                 ) -> dict[str, tuple[float, float, float]]:
        """Forecast from the current twin state and commanded loads: {node: (mean, lo90, hi90)} degC."""
        return self.net.forecast(self._X[0], horizon_s, self._P, self.env, self.t_s, ensemble=ensemble,
                                 seed=self.seed if seed is None else seed)

    def forecast_from_ensemble(self, horizon_s: float) -> dict[str, tuple[float, float, float]]:
        """Forecast propagating the stage's own (already diverged) ensemble members."""
        X = self._X
        t = 0.0
        dt = float(min(10.0, max(self.step_us / 1e6, horizon_s / 30.0)))
        while t < horizon_s - 1e-9:
            h = min(dt, horizon_s - t)
            X = self.net.step_batch(X, h, self._P, self.env, self.t_s + t, self._params)
            t += h
        return summarize_ensemble(self.net.node_ids, X - K0)

    # ------------------------------------------------------------------ helpers
    def _env(self, t_us: int, payload: Any) -> Envelope:
        self._seq += 1
        return Envelope(source_id=self.source_id, kind=SourceKind.GROUND, seq=self._seq, t_aligned_us=t_us,
                        payload=payload)

    def _do_step(self, dt_us: int) -> None:
        t0 = self.t_s
        self._X = self.net.step_batch(self._X, dt_us / 1e6, self._P, self.env, t0, self._params)
        self.t_us = int(self.t_us) + dt_us  # type: ignore[arg-type]
        if self.ensemble >= 2:
            std = self._X[1:].std(axis=0, ddof=1)
        else:
            std = np.zeros(self.net.n)
        self._sigma_model = np.sqrt(std * std + self.model_sigma_floor_c ** 2)

    def _predictions(self) -> list[Envelope]:
        out = []
        t = int(self.t_us)  # type: ignore[arg-type]
        nom = self._X[0] - K0
        half = Z90 * self._sigma_model
        for i, nid in enumerate(self.net.node_ids):
            v = float(nom[i])
            out.append(self._env(t, TwinPrediction(node=nid, temp_c=v, band_lo_c=v - float(half[i]),
                                                   band_hi_c=v + float(half[i]), horizon_s=0.0)))
        return out

    def _advance_to(self, t_us: int) -> list[Envelope]:
        out: list[Envelope] = []
        if self.t_us is None:
            self.t_us = t_us
            self._t_start_us = t_us
            return out
        n_steps = (t_us - self.t_us) // self.step_us
        if n_steps <= 0:
            return out
        if n_steps * self.step_us > self.max_fine_gap_us:
            # cross the gap with large implicit steps, finish with one fine step on the grid
            target = self.t_us + (n_steps - 1) * self.step_us
            while self.t_us < target:
                self._do_step(min(self.coarse_step_us, target - self.t_us))
            self._steps += 1
            self._do_step(self.step_us)
            out.extend(self._predictions())
            return out
        for _ in range(n_steps):
            self._do_step(self.step_us)
            self._steps += 1
            if self._steps % self.decimation == 0:
                out.extend(self._predictions())
        return out

    # ------------------------------------------------------------------ Stage API
    def process(self, env: Envelope) -> list[Envelope]:
        """Consume one envelope; return predictions for elapsed steps plus any residual."""
        p = env.payload
        if not isinstance(p, (LoadCommand, ThermalReading, PowerReading)):
            return []
        out = self._advance_to(int(env.t_aligned_us))
        t = int(env.t_aligned_us)
        if isinstance(p, LoadCommand):
            if p.group in self.power.groups and (self.load_sources is None or env.source_id in self.load_sources):
                pw = float(p.power_w)
                if math.isfinite(pw):
                    self.loads[p.group] = pw
                    self._P = self._power_vec()
        elif isinstance(p, ThermalReading):
            out.extend(self._thermal_residual(t, p, env.source_id))
        else:
            out.extend(self._power_residual(t, p))
        return out

    def _thermal_residual(self, t_us: int, p: ThermalReading, source_id: str = "") -> list[Envelope]:
        try:
            i = self.net.index(p.node)
        except KeyError:
            return []
        temp_c = float(p.temp_c)
        if not math.isfinite(temp_c) or temp_c <= -K0:
            return []
        meas_k = temp_c + K0
        primary = is_primary(p.node, source_id, self.primary_source)
        if (primary and self.init_from_measurement and p.node not in self._seen and self._t_start_us is not None
                and t_us - self._t_start_us <= self.init_window_us):
            self._X[:, i] = meas_k
            self._init_vals[p.node] = meas_k
            # nodes that have no reading (yet) start at the mean of the initial readings
            unseen = [j for j, nid in enumerate(self.net.node_ids) if nid not in self._init_vals]
            if unseen:
                self._X[:, unseen] = float(np.mean(list(self._init_vals.values())))
        value = meas_k - float(self._X[0, i])
        sig_m = float(self._sigma_model[i])
        sensor = self.sensor_sigma_c if primary else self.source_sigma_c.get(short_source(source_id),
                                                                            self.sensor_sigma_c)
        sigma = float(np.hypot(sig_m, sensor))
        whitened = value / sigma if sigma > 0.0 else 0.0
        res = Residual(channel=thermal_channel(p.node, source_id, self.primary_source), value=value, sigma=sigma,
                       whitened=whitened)
        if primary:
            self._seen.add(p.node)
            last = self._last_meas_us.get(p.node)
            if self.assim_gain_per_s > 0.0 and last is not None and t_us > last:
                a = min(1.0, self.assim_gain_per_s * (t_us - last) / 1e6)
                self._X[:, i] += a * (meas_k - self._X[0, i])
            if last is None or t_us > last:
                self._last_meas_us[p.node] = t_us
        return [self._env(t_us, res)]

    def _power_residual(self, t_us: int, p: PowerReading) -> list[Envelope]:
        pw = float(p.power_w)
        if p.channel not in self.power.groups or not math.isfinite(pw):
            return []
        cmd = float(self.loads.get(p.channel, 0.0))
        value = pw - cmd
        sigma = self.power_sigma_w
        whitened = value / sigma if sigma > 0.0 else 0.0
        res = Residual(channel=f"power.{p.channel}", value=value, sigma=sigma, whitened=whitened)
        return [self._env(t_us, res)]
