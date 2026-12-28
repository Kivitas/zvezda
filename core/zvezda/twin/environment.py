"""Thermal environments for the ZVEZDA twin.

An environment turns the network's per-node surface properties into a *boundary*
for the solver, at a given time:

    q_w      absorbed external heat (W), independent of node temperature
    g_w_k    linear conductance to a sink (W/K) at temperature ``t_lin_k``
    r_w_k4   radiative coupling to a sink (W/K^4, i.e. sigma*eps*A) at ``t_rad_k``

The network then adds ``q - g (T - T_lin) - r (T^4 - T_rad^4)`` to each node.

Two environments are provided:

* :class:`OrbitEnvironment` -- circular LEO, sun-pointing attitude: direct sun
  (switched off in eclipse with a short linear penumbra), albedo proportional to
  ``max(0, cos(orbit angle))`` (sub-solar point at angle 0), constant Earth IR, and
  radiation to deep space (~3 K).
* :class:`LabEnvironment` -- bench rig in a room: natural convection ``h*A*(T - T_room)``,
  radiation to the room walls, and conduction into mounts (a fixed-temperature sink).
"""
from __future__ import annotations

import math
import weakref
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

import numpy as np

if TYPE_CHECKING:  # pragma: no cover
    from .network import ThermalNetwork

SIGMA_SB = 5.670374419e-8  # W/m^2/K^4
K0 = 273.15


@dataclass(frozen=True)
class Boundary:
    """Per-node boundary terms (arrays of length n_nodes)."""
    q_w: np.ndarray
    g_w_k: np.ndarray
    t_lin_k: np.ndarray
    r_w_k4: np.ndarray
    t_rad_k: np.ndarray


class Environment:
    """Base class. Subclasses implement :meth:`boundary`."""

    kind: str = "base"

    def boundary(self, net: ThermalNetwork, t_s: float) -> Boundary:  # pragma: no cover - interface
        raise NotImplementedError

    def external_heat_w(self, net: ThermalNetwork, t_s: float) -> dict[str, float]:
        """Absorbed external heat per node (W) at time ``t_s``. Useful for TVAC-lite heater profiles."""
        b = self.boundary(net, t_s)
        return {nid: float(q) for nid, q in zip(net.node_ids, b.q_w)}


class OrbitEnvironment(Environment):
    """Circular LEO, sun-pointing, with eclipse.

    Orbit angle ``theta = 2*pi*(t + phase0_s)/period_s``; the sub-solar point is at
    ``theta = 0`` and eclipse is centred on ``theta = pi`` and lasts
    ``eclipse_fraction * period_s``. Node surfaces use ``sun_view`` (projected-area
    factor towards the sun) and ``earth_view`` (view factor to Earth).
    """

    kind = "orbit"

    def __init__(
        self,
        period_s: float = 5400.0,
        eclipse_fraction: float = 0.35,
        solar_flux_w_m2: float = 1361.0,
        albedo: float = 0.30,
        earth_ir_w_m2: float = 237.0,
        t_space_k: float = 3.0,
        phase0_s: float = 0.0,
        penumbra_s: float = 10.0,
    ) -> None:
        if not 0.0 <= eclipse_fraction < 1.0:
            raise ValueError("eclipse_fraction must be in [0, 1)")
        self.period_s = float(period_s)
        self.eclipse_fraction = float(eclipse_fraction)
        self.solar_flux_w_m2 = float(solar_flux_w_m2)
        self.albedo = float(albedo)
        self.earth_ir_w_m2 = float(earth_ir_w_m2)
        self.t_space_k = float(t_space_k)
        self.phase0_s = float(phase0_s)
        self.penumbra_s = float(penumbra_s)

    def orbit_angle(self, t_s: float) -> float:
        """Orbit angle in radians, wrapped to [0, 2*pi)."""
        return (2.0 * math.pi * (t_s + self.phase0_s) / self.period_s) % (2.0 * math.pi)

    def sun_fraction(self, t_s: float) -> float:
        """1.0 in full sun, 0.0 in umbra, linear ramp over ``penumbra_s`` at each edge."""
        if self.eclipse_fraction <= 0.0:
            return 1.0
        # time from eclipse centre, in seconds, wrapped to [-P/2, P/2)
        tc = ((t_s + self.phase0_s) - 0.5 * self.period_s) % self.period_s
        if tc >= 0.5 * self.period_s:
            tc -= self.period_s
        half = 0.5 * self.eclipse_fraction * self.period_s
        d = abs(tc) - half  # >0 outside eclipse
        if self.penumbra_s <= 0.0:
            return 1.0 if d > 0 else 0.0
        return float(min(1.0, max(0.0, 0.5 + d / self.penumbra_s)))

    def in_eclipse(self, t_s: float) -> bool:
        """True when the spacecraft is (mostly) in Earth's shadow."""
        return self.sun_fraction(t_s) < 0.5

    def boundary(self, net: ThermalNetwork, t_s: float) -> Boundary:
        s = self.sun_fraction(t_s)
        c = max(0.0, math.cos(self.orbit_angle(t_s)))
        a, eps, alpha = net.area_m2, net.emissivity, net.absorptivity
        q = a * alpha * self.solar_flux_w_m2 * (s * net.sun_view + self.albedo * c * s * net.earth_view)
        q = q + a * eps * self.earth_ir_w_m2 * net.earth_view
        n = len(a)
        zeros = np.zeros(n)
        return Boundary(
            q_w=q,
            g_w_k=zeros,
            t_lin_k=zeros,
            r_w_k4=SIGMA_SB * eps * a,
            t_rad_k=np.full(n, self.t_space_k),
        )


class LabEnvironment(Environment):
    """Bench rig: convection to room air, radiation to room, conduction into mounts.

    ``mounts`` maps node id -> conductance (W/K) to the mount/table at ``t_mount_c``
    (defaults to room temperature). Convection uses each node's ``area_m2`` (exposed area).
    """

    kind = "lab"

    def __init__(
        self,
        t_room_c: float = 22.0,
        h_w_m2k: float = 7.0,
        mounts: dict[str, float] | None = None,
        t_mount_c: float | None = None,
        radiation: bool = True,
    ) -> None:
        self.t_room_c = float(t_room_c)
        self.h_w_m2k = float(h_w_m2k)
        self.mounts = dict(mounts or {})
        self.t_mount_c = float(t_room_c if t_mount_c is None else t_mount_c)
        self.radiation = bool(radiation)
        self._cache: tuple[weakref.ref[ThermalNetwork], tuple[Any, ...], Boundary] | None = None

    def boundary(self, net: ThermalNetwork, t_s: float) -> Boundary:
        key = (
            self.t_room_c,
            self.h_w_m2k,
            self.t_mount_c,
            self.radiation,
            tuple(sorted(self.mounts.items())),
            tuple(net.node_ids),
            net.area_m2.tobytes(),
            net.emissivity.tobytes(),
        )
        if self._cache is not None and self._cache[0]() is net and self._cache[1] == key:
            return self._cache[2]
        n = len(net.node_ids)
        g_conv = self.h_w_m2k * net.area_m2
        g_mount = np.zeros(n)
        for nid, g in self.mounts.items():
            g_mount[net.index(nid)] += float(g)
        g = g_conv + g_mount
        t_room = self.t_room_c + K0
        t_mount = self.t_mount_c + K0
        with np.errstate(invalid="ignore", divide="ignore"):
            t_lin = np.where(g > 0, (g_conv * t_room + g_mount * t_mount) / np.where(g > 0, g, 1.0), t_room)
        r = SIGMA_SB * net.emissivity * net.area_m2 if self.radiation else np.zeros(n)
        b = Boundary(q_w=np.zeros(n), g_w_k=g, t_lin_k=t_lin, r_w_k4=r, t_rad_k=np.full(n, t_room))
        self._cache = (weakref.ref(net), key, b)
        return b


def make_environment(cfg: dict[str, Any] | None) -> Environment:
    """Build an environment from the YAML ``environment:`` mapping (``type: orbit|lab``)."""
    cfg = dict(cfg or {})
    kind = str(cfg.pop("type", "orbit")).lower()
    if kind == "orbit":
        return OrbitEnvironment(**cfg)
    if kind == "lab":
        return LabEnvironment(**cfg)
    raise ValueError(f"unknown environment type {kind!r} (expected 'orbit' or 'lab')")
