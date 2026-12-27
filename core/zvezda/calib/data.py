"""Calibration input: recorded runs (MCAP or in-memory envelopes) resampled onto a fixed time grid.

A :class:`RunData` holds, on a grid ``t_s[k] = k * dt_s`` (seconds since the first probe reading):

* ``meas_c`` (N, n): probe temperature per node (mean of the readings in ``(t_k - dt/2, t_k + dt/2]``,
  NaN where a node had no finite reading),
* ``loads`` (N, n_groups): the load per group acting over the step ``k-1 -> k`` (piecewise constant,
  sampled at mid-step), from what the node *applied*: the supervisor's ``LoadCommand`` echoes, with
  the heater group corrected from housekeeping ``heater_w`` exactly as the HIL ground twin does,
* ``room_c`` (N,): room temperature (a probe on node ``room_node`` if recorded, else the config value),
* ``power_meas`` (N, n_groups): INA226-measured power where recorded (diagnostic; NaN elsewhere).
"""
from __future__ import annotations

import hashlib
import math
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any

import numpy as np

from zvezda.messages import Envelope, Housekeeping, LoadCommand, PowerReading, ThermalReading
from zvezda.twin import PowerModel, ThermalNetwork

SUPERVISOR_SOURCE = "onboard.supervisor"
PROBE_SOURCES = ("hw.probe.{node}", "sim.probe.{node}")
HEATER_KEY = "heater_w"


def file_sha256(path: str | Path) -> str:
    """SHA-256 (hex) of a file's bytes."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def read_envelopes(path: str | Path) -> list[Envelope]:
    """All envelopes of an MCAP recording (log-time order)."""
    from zvezda.record import Replayer

    with Replayer(path, types=("thermal", "power", "load_cmd", "housekeeping")) as rp:
        return list(rp)


@dataclass
class RunData:
    """One recorded run on a fixed grid (see module docstring)."""
    t_s: np.ndarray
    meas_c: np.ndarray
    loads: np.ndarray
    room_c: np.ndarray
    node_ids: list[str]
    groups: list[str]
    dt_s: float
    t0_us: int = 0
    power_meas: np.ndarray | None = None
    source: dict[str, Any] = field(default_factory=dict)   # {"path", "sha256", "label"} when from a file

    @property
    def n_steps(self) -> int:
        return len(self.t_s)

    @property
    def duration_s(self) -> float:
        return float(self.t_s[-1] - self.t_s[0]) if len(self.t_s) else 0.0

    def slice(self, t0_s: float, t1_s: float | None = None) -> RunData:
        """Sub-run between ``t0_s`` and ``t1_s`` (grid seconds); time restarts at 0, first sample = start."""
        t1 = math.inf if t1_s is None else t1_s
        idx = np.flatnonzero((self.t_s >= t0_s - 1e-9) & (self.t_s <= t1 + 1e-9))
        if len(idx) < 2:
            raise ValueError("slice holds fewer than two samples")
        sl = slice(int(idx[0]), int(idx[-1]) + 1)
        pm = None if self.power_meas is None else self.power_meas[sl]
        return replace(self, t_s=self.t_s[sl] - self.t_s[sl][0], meas_c=self.meas_c[sl], loads=self.loads[sl],
                       room_c=self.room_c[sl], power_meas=pm, t0_us=self.t0_us + round(self.t_s[sl][0] * 1e6),
                       source={**self.source, "slice_s": [float(t0_s), None if t1_s is None else float(t1_s)]})

    def initial_temps_c(self) -> np.ndarray:
        """First finite reading per node (as the twin initialises); unseen nodes get the mean."""
        out = np.full(len(self.node_ids), np.nan)
        for i in range(len(self.node_ids)):
            col = self.meas_c[:, i]
            ok = np.flatnonzero(np.isfinite(col[: max(1, round(30.0 / self.dt_s))]))
            if len(ok):
                out[i] = col[ok[0]]
        if np.all(np.isnan(out)):
            out[:] = float(self.room_c[0])
        out[np.isnan(out)] = float(np.nanmean(out))
        return out

    def heat_w(self, power: PowerModel, net: ThermalNetwork) -> np.ndarray:
        """Heat per node (N, n) from the loads (cached per distinct load state)."""
        cache: dict[tuple[float, ...], np.ndarray] = {}
        out = np.zeros((self.n_steps, net.n))
        for k in range(self.n_steps):
            key = tuple(float(v) for v in self.loads[k])
            if key not in cache:
                cache[key] = net.power_vector(power.node_heat_w(dict(zip(self.groups, key))))
            out[k] = cache[key]
        return out


def _probe_node(env: Envelope, nodes: set[str], patterns: Sequence[str]) -> str | None:
    p = env.payload
    if not isinstance(p, ThermalReading) or p.node not in nodes:
        return None
    return p.node if any(env.source_id == pat.format(node=p.node) for pat in patterns) else None


def extract_run(envelopes: Iterable[Envelope], net: ThermalNetwork, power: PowerModel, *, dt_s: float = 1.0,
                probe_sources: Sequence[str] = PROBE_SOURCES, room_node: str | None = "room",
                t_room_c: float | None = None, load_sources: Iterable[str] = (SUPERVISOR_SOURCE,),
                heater_group: str = "heater_1", source: Mapping[str, Any] | None = None) -> RunData:
    """Resample an envelope stream onto a ``dt_s`` grid (see module docstring).

    ``t_room_c`` defaults to the lab environment's ``t_room_c``; a ``ThermalReading`` for
    ``room_node`` (any source) overrides it with the measured room temperature (held between samples).
    """
    if dt_s <= 0:
        raise ValueError("dt_s must be > 0")
    nodes = list(net.node_ids)
    node_set = set(nodes)
    groups = list(power.groups)
    gidx = {g: j for j, g in enumerate(groups)}
    load_sources = frozenset(load_sources)
    if t_room_c is None:
        t_room_c = float(getattr(net.environment, "t_room_c", 22.0))
    probes: list[tuple[int, int, float]] = []      # (t_us, node index, value)
    load_events: list[tuple[int, int, float]] = []
    room: list[tuple[int, float]] = []
    pw: list[tuple[int, int, float]] = []
    for env in envelopes:
        p = env.payload
        t = int(env.t_aligned_us)
        if isinstance(p, ThermalReading):
            if room_node is not None and p.node == room_node and math.isfinite(p.temp_c):
                room.append((t, float(p.temp_c)))
                continue
            nid = _probe_node(env, node_set, probe_sources)
            if nid is not None and math.isfinite(p.temp_c):
                probes.append((t, net.index(nid), float(p.temp_c)))
        elif isinstance(p, LoadCommand):
            if env.source_id in load_sources and p.group in gidx:
                load_events.append((t, gidx[p.group], float(p.power_w)))
        elif isinstance(p, Housekeeping):
            w = p.params.get(HEATER_KEY)
            if w is not None and math.isfinite(w) and heater_group in gidx:
                load_events.append((t, gidx[heater_group], float(w)))
        elif isinstance(p, PowerReading) and p.channel in gidx and math.isfinite(p.power_w):
            pw.append((t, gidx[p.channel], float(p.power_w)))
    if not probes:
        raise ValueError("no probe readings in the run")
    probes.sort(key=lambda x: x[0])
    t0 = probes[0][0]
    t_end = probes[-1][0]
    dt_us = round(dt_s * 1e6)
    n_steps = int((t_end - t0) // dt_us) + 1
    t_grid = np.arange(n_steps) * dt_s
    acc = np.zeros((n_steps, len(nodes)))
    cnt = np.zeros((n_steps, len(nodes)))
    for t, i, v in probes:
        k = math.floor((t - t0 + dt_us / 2 - 1) / dt_us)
        if 0 <= k < n_steps:
            acc[k, i] += v
            cnt[k, i] += 1
    with np.errstate(invalid="ignore", divide="ignore"):
        meas = np.where(cnt > 0, acc / np.maximum(cnt, 1), np.nan)
    # loads: piecewise constant, value at mid-step of k-1 -> k
    loads = np.tile(np.array([power.groups[g].nominal_w for g in groups], dtype=float), (n_steps, 1))
    load_events.sort(key=lambda x: x[0])
    cur = loads[0].copy()
    e = 0
    for k in range(n_steps):
        t_mid = t0 + k * dt_us - dt_us // 2
        while e < len(load_events) and load_events[e][0] <= t_mid:
            cur[load_events[e][1]] = load_events[e][2]
            e += 1
        loads[k] = cur
    room_c = np.full(n_steps, float(t_room_c))
    if room:
        room.sort(key=lambda x: x[0])
        tr = np.array([(t - t0) / 1e6 for t, _ in room])
        vr = np.array([v for _, v in room])
        room_c = np.interp(t_grid, tr, vr)
    power_meas = None
    if pw:
        pacc = np.zeros((n_steps, len(groups)))
        pcnt = np.zeros((n_steps, len(groups)))
        for t, j, v in pw:
            k = math.floor((t - t0 + dt_us / 2 - 1) / dt_us)
            if 0 <= k < n_steps:
                pacc[k, j] += v
                pcnt[k, j] += 1
        with np.errstate(invalid="ignore", divide="ignore"):
            power_meas = np.where(pcnt > 0, pacc / np.maximum(pcnt, 1), np.nan)
    return RunData(t_s=t_grid, meas_c=meas, loads=loads, room_c=room_c, node_ids=nodes, groups=groups,
                   dt_s=float(dt_s), t0_us=t0, power_meas=power_meas, source=dict(source or {}))


def load_run(path: str | Path, net: ThermalNetwork, power: PowerModel, **kw: Any) -> RunData:
    """:func:`extract_run` on an MCAP recording; the run's ``source`` cites the file and its SHA-256."""
    p = Path(path)
    src = {"path": str(p), "sha256": file_sha256(p), "label": p.stem}
    return extract_run(read_envelopes(p), net, power, source=src, **kw)
