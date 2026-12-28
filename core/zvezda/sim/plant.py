"""SIM plant: the "real spacecraft" of a simulation run.

The plant holds a TRUTH copy of the thermal/power model (``config/thermal/spacecraft.yaml``)
whose parameters are perturbed deterministically from the seed, so the twin (which uses the
nominal parameters) is wrong by a few percent, as it would be against real hardware. It
applies only the ``LoadCommand`` envelopes emitted by the onboard supervisor plus hidden
fault effects, steps the physics at 10 Hz from message time and produces sensor envelopes:

* ``sim.probe.<node>``  ThermalReading, 1 Hz, DS18B20-like (noise + 0.0625 degC LSB + bias)
* ``sim.ir_array``      ThermalReading for a few nodes, 0.5 Hz (independent second source)
* ``sim.power.<group>`` PowerReading per load group, 2 Hz (INA226-like noise)
* ``sim.truth``         Housekeeping ``{"limit_cross.<node>": T}`` when the truth temperature of a
  node first crosses its ``limit_c`` (feeds the autopsy's "naive limit alarm" line only)

Faults (names match the autopsy signature library) are switched on and off by the
``FAULT_INJECTED`` / ``FAULT_CLEARED`` events of the telecommand service
(:meth:`Plant.on_event`); the plant never emits fault events itself.

=========================  ==============  ===========================================================
fault                      target          magnitude
=========================  ==============  ===========================================================
parasitic_load             load group      extra W drawn on that rail (gone while the group is off)
heatsink_degraded          node            >1: resistance multiplier (G / m); <=1: conductance factor
probe_drift                node            degC per minute added to that probe
sensor_stuck               node            ignored; probe output frozen at its last value
sensor_noise_burst         node            extra noise sigma (degC) on that probe
sensor_dropout             node / source   ignored; source stops sending (its seq keeps counting)
battery_resistance_rise    (battery)       factor on battery internal resistance
regulator_efficiency_drop  (regulator)     efficiency loss; >= 1 is read as percentage points
=========================  ==============  ===========================================================
"""
from __future__ import annotations

import copy
import math
from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    PowerReading,
    SourceKind,
    ThermalReading,
)
from zvezda.twin import PowerModel, ThermalNetwork

REPO_ROOT = Path(__file__).resolve().parents[3]
SPACECRAFT_YAML = REPO_ROOT / "config" / "thermal" / "spacecraft.yaml"
PLANT_YAML = REPO_ROOT / "config" / "sim" / "plant.yaml"

SUPERVISOR_SOURCE = "onboard.supervisor"
STEP_US = 100_000
K0 = 273.15

FAULT_NAMES = (
    "parasitic_load", "heatsink_degraded", "probe_drift", "sensor_stuck", "sensor_noise_burst",
    "sensor_dropout", "battery_resistance_rise", "regulator_efficiency_drop",
)


@dataclass
class ActiveFault:
    """A fault currently applied to the plant."""
    fault: str
    target: str
    magnitude: float
    t_on_us: int
    data: dict[str, Any] = field(default_factory=dict)


class _Source:
    """Envelope builder with a contiguous sequence number per source."""

    def __init__(self, source_id: str) -> None:
        self.source_id = source_id
        self.seq = 0

    def make(self, t_us: int, payload: Any) -> Envelope:
        env = Envelope(source_id=self.source_id, kind=SourceKind.SIM, seq=self.seq, t_aligned_us=t_us,
                       payload=payload, t_sample_device_us=t_us, t_host_rx_us=t_us)
        self.seq += 1
        return env

    def skip(self) -> None:
        """A sample lost on the way (dropout): the device counter still advances."""
        self.seq += 1


def _ln(rng: np.random.Generator, sig: float) -> float:
    return float(math.exp(sig * rng.standard_normal() - 0.5 * sig * sig)) if sig > 0 else 1.0


class Plant:
    """Truth model + sensors + fault effects (see module docstring).

    Args:
        seed: run seed; truth parameters, sensor biases and noise all derive from it.
        spacecraft: thermal/power config shared with the twin.
        plant_config: perturbation and sensor settings (``config/sim/plant.yaml``).
    """

    def __init__(self, seed: int = 0, spacecraft: str | Path = SPACECRAFT_YAML,
                 plant_config: str | Path | Mapping[str, Any] = PLANT_YAML) -> None:
        self.seed = int(seed)
        with open(spacecraft, encoding="utf-8") as f:
            self.base_cfg: dict[str, Any] = yaml.safe_load(f)
        if isinstance(plant_config, Mapping):
            self.pcfg = dict(plant_config)
        else:
            with open(plant_config, encoding="utf-8") as f:
                self.pcfg = yaml.safe_load(f)
        self.nominal_net = ThermalNetwork.from_dict(self.base_cfg)
        self.node_ids = list(self.nominal_net.node_ids)
        self.limits = {n.id: n.limit_c for n in self.nominal_net.nodes}
        self.reset()

    # ------------------------------------------------------------------ setup
    def reset(self) -> None:
        """Rebuild truth from the seed and spin it up to a periodic orbit state at t = 0."""
        rng = np.random.default_rng([self.seed, 0x5A1])
        self._rng = np.random.default_rng([self.seed, 0x5E7])
        pert = self.pcfg.get("perturbation") or {}
        cfg = copy.deepcopy(self.base_cfg)
        for nd in cfg["nodes"]:
            nd["C_j_per_k"] = float(nd["C_j_per_k"]) * _ln(rng, pert.get("c_rel", 0.0))
            if nd.get("surface"):
                nd["surface"]["area_m2"] = float(nd["surface"]["area_m2"]) * _ln(rng, pert.get("env_rel", 0.0))
        for lk in cfg.get("links") or []:
            lk["G_w_per_k"] = float(lk["G_w_per_k"]) * _ln(rng, pert.get("g_rel", 0.0))
        for lk in cfg.get("radiative") or []:
            lk["area_m2"] = float(lk["area_m2"]) * _ln(rng, pert.get("rad_rel", 0.0))
        pw = cfg["power"]
        eta = float(pw["regulator"]["efficiency"]) + pert.get("efficiency_abs", 0.0) * float(rng.standard_normal())
        pw["regulator"]["efficiency"] = min(0.99, max(0.5, eta))
        pw["battery"]["r_int_ohm"] = float(pw["battery"]["r_int_ohm"]) * _ln(rng, pert.get("r_int_rel", 0.0))
        self.truth_cfg = cfg
        self.truth_eta = float(pw["regulator"]["efficiency"])
        self.truth_r_int = float(pw["battery"]["r_int_ohm"])
        self.net = ThermalNetwork.from_dict(cfg)
        self.env = self.net.environment
        self.power = PowerModel.from_dict(cfg)
        self.groups = list(self.power.groups)

        sens = self.pcfg.get("sensors") or {}
        self.probe_cfg = dict(sens.get("probe") or {})
        self.ir_cfg = dict(sens.get("ir_array") or {})
        self.pw_cfg = dict(sens.get("power") or {})
        self.ir_nodes = [n for n in self.ir_cfg.get("nodes", []) if n in self.node_ids]
        self.probe_bias = {n: float(self.probe_cfg.get("bias_sigma_c", 0.0) * rng.standard_normal())
                           for n in self.node_ids}
        self.ir_bias = {n: float(self.ir_cfg.get("bias_sigma_c", 0.0) * rng.standard_normal()) for n in self.ir_nodes}
        self.rails_v = {g: float((self.pw_cfg.get("rails_v") or {}).get(g, 5.0)) for g in self.groups}

        self.probe_period_us = round(float(self.probe_cfg.get("period_s", 1.0)) * 1e6)
        self.ir_period_us = round(float(self.ir_cfg.get("period_s", 2.0)) * 1e6)
        self.pw_period_us = round(float(self.pw_cfg.get("period_s", 0.5)) * 1e6)

        self.src_probe = {n: _Source(f"sim.probe.{n}") for n in self.node_ids}
        self.src_ir = _Source("sim.ir_array")
        self.src_power = {g: _Source(f"sim.power.{g}") for g in self.groups}
        self.src_truth = _Source("sim.truth")

        self.applied: dict[str, float] = self.power.nominal_loads()
        self.faults: list[ActiveFault] = []
        self._last_probe: dict[str, float] = {}
        self._limit_armed = {n: True for n in self.node_ids}
        self.limit_crossings: list[tuple[int, str, float]] = []
        self.t_us = 0
        self._dirty = True
        self._P = np.zeros(self.net.n)
        self._active_net = self.net
        self.x = self._spin_up()

    def _spin_up(self) -> np.ndarray:
        su = self.pcfg.get("spin_up") or {}
        orbits = float(su.get("orbits", 2.0))
        dt = float(su.get("dt_s", 10.0))
        P = self.net.power_vector(self.power.node_heat_w(self.applied))
        x = self.net.initial_state()
        period = float(getattr(self.env, "period_s", 5400.0))
        n = round(orbits * period / dt)
        t = -n * dt
        for _ in range(n):
            x = self.net.step(x, dt, P, self.env, t)
            t += dt
        return x

    # ------------------------------------------------------------------ truth
    def truth_c(self) -> dict[str, float]:
        """Truth temperatures (degC)."""
        return self.net.temps_c(self.x)

    def _faults(self, name: str) -> list[ActiveFault]:
        return [f for f in self.faults if f.fault == name]

    def _rebuild(self) -> None:
        """Recompute the active network / power model / heat vector after a load or fault change."""
        cfg = self.truth_cfg
        hs = self._faults("heatsink_degraded")
        if hs:
            cfg = copy.deepcopy(self.truth_cfg)
            for f in hs:
                m = f.magnitude
                if not math.isfinite(m) or m <= 0.0:
                    continue
                factor = 1.0 / m if m > 1.0 else max(m, 1e-3)
                for lk in cfg.get("links") or []:
                    if f.target in (lk["a"], lk["b"]):
                        lk["G_w_per_k"] = float(lk["G_w_per_k"]) * factor
            self._active_net = ThermalNetwork.from_dict(cfg)
        else:
            self._active_net = self.net
        eta = self.truth_eta
        for f in self._faults("regulator_efficiency_drop"):
            d = f.magnitude / 100.0 if f.magnitude >= 1.0 else f.magnitude
            eta -= d
        r_int = self.truth_r_int
        for f in self._faults("battery_resistance_rise"):
            r_int *= max(f.magnitude, 0.0)
        self._power_active = PowerModel(self.power.groups, regulator_node=self.power.regulator_node,
                                        regulator_efficiency=min(1.0, max(0.05, eta)),
                                        battery_node=self.power.battery_node,
                                        battery_voltage_v=self.power.battery_voltage_v,
                                        battery_r_int_ohm=r_int)
        self._P = self._active_net.power_vector(self._power_active.node_heat_w(self.applied, self.parasitic_w()))
        self._dirty = False

    def parasitic_w(self) -> dict[str, float]:
        """Hidden extra power per load group (only while the group is switched on)."""
        out: dict[str, float] = {}
        for f in self._faults("parasitic_load"):
            if f.target in self.power.groups and self.applied.get(f.target, 0.0) > 0.0:
                out[f.target] = out.get(f.target, 0.0) + max(0.0, f.magnitude)
        return out

    # ------------------------------------------------------------------ inputs
    def on_envelope(self, env: Envelope) -> None:
        """Apply supervisor load commands and FAULT_INJECTED / FAULT_CLEARED events; ignore the rest."""
        p = env.payload
        if isinstance(p, LoadCommand):
            if env.source_id == SUPERVISOR_SOURCE and p.group in self.power.groups:
                self.applied[p.group] = max(0.0, float(p.power_w))
                self._dirty = True
        elif isinstance(p, Event):
            self.on_event(env.t_aligned_us, p)

    def on_event(self, t_us: int, ev: Event) -> None:
        """Switch faults on/off from telecommand service events."""
        if ev.code == "FAULT_INJECTED":
            d = ev.data or {}
            name = str(d.get("fault", ""))
            if name not in FAULT_NAMES:
                return
            target = str(d.get("target", ""))
            if name == "battery_resistance_rise":
                target = target or "battery"
            if name == "regulator_efficiency_drop":
                target = target or "regulator"
            mag = float(d.get("magnitude", 0.0))
            if name == "heatsink_degraded" and (not math.isfinite(mag) or mag <= 0.0):
                raise ValueError(f"heatsink_degraded magnitude must be finite and > 0, got {mag!r}")
            self.faults.append(ActiveFault(name, target, mag, t_us, dict(d)))
            self._dirty = True
        elif ev.code == "FAULT_CLEARED":
            name = str((ev.data or {}).get("fault", ""))
            before = len(self.faults)
            self.faults = [f for f in self.faults if not (name in ("all", "*") or f.fault == name)]
            if len(self.faults) != before:
                self._dirty = True

    # ------------------------------------------------------------------ stepping
    def step(self, t_us: int) -> list[Envelope]:
        """Advance truth to ``t_us`` (one 100 ms step) and return the sensor envelopes due at ``t_us``."""
        if self._dirty:
            self._rebuild()
        dt_us = t_us - self.t_us
        if dt_us > 0:
            self.x = self._active_net.step(self.x, dt_us / 1e6, self._P, self.env, self.t_us / 1e6)
            self.t_us = t_us
        out: list[Envelope] = []
        truth = self.x - K0
        for i, nid in enumerate(self.node_ids):
            T = float(truth[i])
            lim = self.limits[nid]
            if self._limit_armed[nid] and T >= lim:
                self._limit_armed[nid] = False
                self.limit_crossings.append((t_us, nid, T))
                out.append(self.src_truth.make(t_us, Housekeeping({f"limit_cross.{nid}": round(T, 4)})))
            elif not self._limit_armed[nid] and T < lim - 2.0:
                self._limit_armed[nid] = True
        if t_us % self.pw_period_us == 2 * STEP_US % self.pw_period_us:
            out += self._power_readings(t_us)
        if t_us % self.probe_period_us == 0:
            out += self._probe_readings(t_us, truth)
        if t_us % self.ir_period_us == 5 * STEP_US % self.ir_period_us:
            out += self._ir_readings(t_us, truth)
        return out

    def _dropped(self, *keys: str) -> bool:
        return any(f.target in keys for f in self._faults("sensor_dropout"))

    def _probe_readings(self, t_us: int, truth: np.ndarray) -> list[Envelope]:
        out = []
        sig = float(self.probe_cfg.get("sigma_c", 0.08))
        q = float(self.probe_cfg.get("quant_c", 0.0625))
        stuck = {f.target for f in self._faults("sensor_stuck")}
        drift = self._faults("probe_drift")
        burst = self._faults("sensor_noise_burst")
        for i, nid in enumerate(self.node_ids):
            noise = sig * float(self._rng.standard_normal())       # always drawn: keeps the stream aligned
            extra = 0.0
            for f in burst:
                if f.target == nid:
                    extra += f.magnitude * float(self._rng.standard_normal())
            src = self.src_probe[nid]
            if self._dropped(nid, src.source_id):
                src.skip()
                continue
            if nid in stuck and nid in self._last_probe:
                v = self._last_probe[nid]
            else:
                v = float(truth[i]) + self.probe_bias[nid] + noise + extra
                for f in drift:
                    if f.target == nid:
                        v += f.magnitude * (t_us - f.t_on_us) / 60e6
                if q > 0:
                    v = round(v / q) * q
                self._last_probe[nid] = v
            out.append(src.make(t_us, ThermalReading(node=nid, temp_c=float(v))))
        return out

    def _ir_readings(self, t_us: int, truth: np.ndarray) -> list[Envelope]:
        if not self.ir_nodes:
            return []
        sig = float(self.ir_cfg.get("sigma_c", 0.3))
        vals = {nid: float(truth[self.node_ids.index(nid)]) + self.ir_bias[nid] + sig * float(self._rng.standard_normal())
                for nid in self.ir_nodes}
        if self._dropped("ir_array", self.src_ir.source_id):
            for _ in self.ir_nodes:
                self.src_ir.skip()
            return []
        return [self.src_ir.make(t_us, ThermalReading(node=nid, temp_c=round(v, 2))) for nid, v in vals.items()]

    def _power_readings(self, t_us: int) -> list[Envelope]:
        out = []
        sig = float(self.pw_cfg.get("sigma_w", 0.01))
        vsig = float(self.pw_cfg.get("voltage_sigma_v", 0.002))
        para = self.parasitic_w()
        for g in self.groups:
            p_true = self.applied.get(g, 0.0) + para.get(g, 0.0)
            pw = p_true + sig * float(self._rng.standard_normal())
            v = self.rails_v[g] + vsig * float(self._rng.standard_normal())
            src = self.src_power[g]
            if self._dropped(g, src.source_id):
                src.skip()
                continue
            current_a = pw / v if abs(v) >= 1e-6 else 0.0
            out.append(
                src.make(
                    t_us,
                    PowerReading(
                        channel=g,
                        voltage_v=round(v, 5),
                        current_a=round(current_a, 6),
                        power_w=round(pw, 6),
                    ),
                )
            )
        return out

    # ------------------------------------------------------------------ queries
    def fault_list(self) -> list[dict[str, Any]]:
        """Active faults as dicts (ground truth; SIM only)."""
        return [{"fault": f.fault, "target": f.target, "magnitude": f.magnitude, "t_on_us": f.t_on_us}
                for f in self.faults]
