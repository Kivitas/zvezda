"""TVAC-lite profile: orbit absorbed heat of one spacecraft node -> bench heater power (plan.md 6.3).

``q(t_orbit)`` = :meth:`OrbitEnvironment.external_heat_w` of ``spacecraft_node`` in the spacecraft
config (direct sun, albedo, Earth IR; zero sun in eclipse). Bench time is compressed:
``t_orbit = compression * t_bench`` (a 90-min orbit with ``compression: 6`` plays in 15 min).
The bench heater power is ``clip(offset_w + gain * q, 0, heater_max_w)`` with ``gain`` from

* ``mode: peak``       -- the orbit peak of ``q`` maps to ``peak_w`` (times ``gain``, default 1),
* ``mode: area_ratio`` -- flux-preserving: ``gain = A_bench / A_spacecraft`` (times ``gain``),
* ``mode: gain``       -- ``gain`` W per W.

Thermal-similarity caveat: compressing time does NOT make the bench a scaled spacecraft. The bench
node's own time constants (minutes) are unchanged, so with compression ``k`` the plate sees the
orbit's power swing ``k`` times faster than its time constant would allow in flight: its
temperature swing is smaller and more phase-lagged than the spacecraft node's, and the room
(convection, ~22 degC) replaces the 3 K sink. TVAC-lite is a *profile replay* that exercises the
twin with an orbit-shaped, eclipse-switched load; it is a valid test of twin tracking (the twin is
driven by the same applied power), not a prediction of flight temperatures. Choose ``k`` so the
compressed eclipse is >= ~2 time constants of the heated node if you want near-quasi-static plateaus.
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
import yaml

from zvezda.sim.plant import REPO_ROOT
from zvezda.twin import OrbitEnvironment, ThermalNetwork

MODES = ("peak", "area_ratio", "gain")


def _repo_path(p: str | Path) -> Path:
    path = Path(p)
    return path if path.is_absolute() else REPO_ROOT / path


@dataclass
class TvacProfile:
    """A TVAC-lite heater profile (see module docstring). Build with :meth:`from_yaml` / :meth:`from_dict`."""
    orbit: OrbitEnvironment
    spacecraft: ThermalNetwork
    spacecraft_node: str
    bench_node: str = "panel_pz"
    group: str = "heater_1"
    heater_max_w: float = 5.0
    compression: float = 6.0
    mode: str = "peak"
    peak_w: float = 4.0
    gain: float = 1.0
    offset_w: float = 0.0
    bench_area_m2: float = 0.0
    update_s: float = 10.0
    deadband_w: float = 0.05
    quantum_w: float = 0.01
    orbits: float = 3.0
    start_delay_s: float = 30.0
    hold_modes: tuple[str, ...] = ("SAFE", "SURVIVAL")
    stale_hk_s: float = 5.0
    name: str = ""
    cfg: dict[str, Any] = field(default_factory=dict, repr=False)

    def __post_init__(self) -> None:
        if self.mode not in MODES:
            raise ValueError(f"scaling mode must be one of {MODES}")
        if not self.compression > 0:
            raise ValueError("compression must be > 0")
        self.spacecraft.index(self.spacecraft_node)
        t = np.linspace(0.0, self.orbit.period_s, 2000, endpoint=False)
        self._q_peak = float(max(self._q(x) for x in t))
        if self.mode == "peak":
            self._gain = self.gain * self.peak_w / self._q_peak if self._q_peak > 0 else 0.0
        elif self.mode == "area_ratio":
            a_sc = self.spacecraft.node(self.spacecraft_node).area_m2
            if a_sc <= 0 or self.bench_area_m2 <= 0:
                raise ValueError("area_ratio scaling needs both node areas")
            self._gain = self.gain * self.bench_area_m2 / a_sc
        else:
            self._gain = self.gain

    # ------------------------------------------------------------ construction
    @classmethod
    def from_dict(cls, d: Mapping[str, Any]) -> TvacProfile:
        d = dict(d)
        orbit = OrbitEnvironment(**dict(d.get("orbit") or {}))
        sc = ThermalNetwork.from_yaml(_repo_path(d.get("spacecraft", "config/thermal/spacecraft.yaml")))
        bench = dict(d.get("bench") or {})
        scaling = dict(d.get("scaling") or {})
        area = float(bench.get("area_m2", 0.0))
        if not area and bench.get("config"):
            try:
                area = ThermalNetwork.from_yaml(_repo_path(bench["config"])).node(
                    str(bench.get("node", "panel_pz"))).area_m2
            except (OSError, KeyError):
                area = 0.0
        safety = dict(d.get("safety") or {})
        return cls(orbit=orbit, spacecraft=sc, spacecraft_node=str(d.get("spacecraft_node", "panel_pz")),
                   bench_node=str(bench.get("node", "panel_pz")), group=str(bench.get("group", "heater_1")),
                   heater_max_w=float(bench.get("heater_max_w", 5.0)),
                   compression=float(d.get("compression", 6.0)), mode=str(scaling.get("mode", "peak")),
                   peak_w=float(scaling.get("peak_w", 4.0)), gain=float(scaling.get("gain", 1.0)),
                   offset_w=float(scaling.get("offset_w", 0.0)), bench_area_m2=area,
                   update_s=float(d.get("update_s", 10.0)), deadband_w=float(d.get("deadband_w", 0.05)),
                   quantum_w=float(d.get("quantum_w", 0.01)), orbits=float(d.get("orbits", 3.0)),
                   start_delay_s=float(d.get("start_delay_s", 30.0)),
                   hold_modes=tuple(safety.get("hold_modes", ("SAFE", "SURVIVAL"))),
                   stale_hk_s=float(safety.get("stale_hk_s", 5.0)), name=str(d.get("name", "")), cfg=d)

    @classmethod
    def from_yaml(cls, path: str | Path) -> TvacProfile:
        with open(_repo_path(path), encoding="utf-8") as f:
            return cls.from_dict(yaml.safe_load(f))

    # ------------------------------------------------------------ profile
    def _q(self, t_orbit_s: float) -> float:
        return float(self.orbit.external_heat_w(self.spacecraft, t_orbit_s)[self.spacecraft_node])

    @property
    def period_bench_s(self) -> float:
        return self.orbit.period_s / self.compression

    @property
    def duration_s(self) -> float:
        """Bench seconds from the first heater command to the end of the last orbit."""
        return self.orbits * self.period_bench_s

    def orbit_heat_w(self, t_bench_s: float) -> float:
        """Absorbed heat of the spacecraft node (W) at bench time ``t_bench_s`` (since profile start)."""
        return self._q(t_bench_s * self.compression)

    def in_eclipse(self, t_bench_s: float) -> bool:
        return self.orbit.in_eclipse(t_bench_s * self.compression)

    def raw_heater_w(self, t_bench_s: float) -> float:
        """Scaled power before clipping."""
        return self.offset_w + self._gain * self.orbit_heat_w(t_bench_s)

    def heater_w(self, t_bench_s: float) -> float:
        """Bench heater power (W), clipped to [0, heater_max_w] and quantised to ``quantum_w``."""
        w = min(max(self.raw_heater_w(t_bench_s), 0.0), self.heater_max_w)
        if self.quantum_w > 0:
            w = round(w / self.quantum_w) * self.quantum_w
        return float(min(w, self.heater_max_w))

    def samples(self, dt_s: float | None = None) -> tuple[np.ndarray, np.ndarray]:
        """(t_bench_s, heater_w) over the whole profile at ``dt_s`` (default: ``update_s``)."""
        dt = float(dt_s or self.update_s)
        t = np.arange(0.0, self.duration_s, dt)
        return t, np.array([self.heater_w(x) for x in t])
