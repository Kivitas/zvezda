"""Feature extraction: incident events + context telemetry -> discrete feature vector.

Every feature and its values are declared in ``config/autopsy/signatures.yaml``
(``features:``). Feature extraction only *measures*; it never looks at
``FAULT_INJECTED`` events or ground truth.

Feature list (see the YAML for value phrases):

* ``power_dir``   direction of ANOM_* alarms on ``power.*`` channels
* ``power_mag``   |mean power residual after onset| / commanded load (small / large)
* ``thermal_dir`` direction of ANOM_* alarms on ``thermal.*`` channels
* ``order``       which class alarmed first (power_first / thermal_first / simultaneous / na)
* ``thermal_spread`` number of alarmed thermal nodes (single / few / many)
* ``primary_role`` majority topology role of alarmed thermal nodes
* ``thermal_on_fired_bus`` alarmed thermal nodes are in the load groups of the alarmed power channels
* ``neighbour_comove`` conductive neighbours of the first thermal node move the same way
* ``cross_check`` a second, independent source (IR array / other probe) on an alarmed node agrees
* ``thermal_trend`` shape of the first thermal residual since onset (step / saturating / linear)
* ``plaus``       most prominent plausibility check (stuck / seq_gap / range / rate)
* ``noise``       rolling scatter of whitened residual differences (low = flat-lined / normal / high)
* ``load_change`` a commanded load changed inside the window
"""
from __future__ import annotations

import math
from collections import Counter, defaultdict
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from zvezda.messages import (
    Envelope,
    Event,
    LoadCommand,
    ModeChange,
    PowerReading,
    Residual,
    Severity,
    ThermalReading,
    TwinPrediction,
)
from zvezda.twin.channels import base_channel

from .signatures import SignatureLibrary

FEATURE_NAMES: tuple[str, ...] = (
    "power_dir", "power_mag", "thermal_dir", "order", "thermal_spread", "primary_role",
    "thermal_on_fired_bus", "neighbour_comove", "cross_check", "thermal_trend", "plaus", "noise",
    "load_change",
)

SEVERITY_ORDER = [Severity.INFO, Severity.LOW, Severity.MEDIUM, Severity.HIGH, Severity.CRITICAL]
_PLAUS_PRIORITY = {"stuck": 0, "seq_gap": 1, "range": 2, "rate": 3}
_EXCLUDED_CODES = ("INCIDENT_", "FAULT_")   # never used as evidence
#: Sources whose ``LoadCommand`` is a load actually applied (the supervisor echoes what it applied;
#: requests it blocked or clamped are not loads). Override with ``meta["load_sources"]`` (None = all).
DEFAULT_LOAD_SOURCES: tuple[str, ...] = ("onboard.supervisor",)


@dataclass(frozen=True)
class Alarm:
    """One anomaly / plausibility event, with a normalised channel."""

    t_us: int
    code: str
    channel: str        # normalised: "thermal.<node>", "power.<group>" or raw id
    raw_channel: str
    cls: str            # "power" | "thermal" | "plaus" | "other"
    direction: str      # "+", "-" or ""
    severity: Severity
    level: str
    first_t_us: int
    message: str
    data: dict[str, Any]

    @property
    def node(self) -> str | None:
        """Thermal node id if the channel is a thermal channel."""
        return _node_of(self.channel)

    @property
    def group(self) -> str | None:
        """Load group id if the channel is a power channel."""
        return self.channel.split(".", 1)[1] if self.channel.startswith("power.") else None


@dataclass
class IncidentData:
    """Parsed incident: alarms plus per-channel context series (all sorted by time)."""

    lib: SignatureLibrary
    alarms: list[Alarm]
    other_events: list[tuple[int, Event]]
    residuals: dict[str, list[tuple[int, float, float, float]]]      # ch -> (t, value, sigma, whitened)
    thermal: dict[str, dict[str, list[tuple[int, float]]]]           # node -> source -> (t, temp)
    power: dict[str, list[tuple[int, float]]]                        # group -> (t, power_w)
    loads: dict[str, list[tuple[int, float]]]                        # group -> (t, commanded W)
    predictions: dict[str, list[tuple[int, float, float, float]]]    # node -> (t, temp, lo, hi)
    modes: list[tuple[int, ModeChange]]
    incident_meta: dict[str, Any] = field(default_factory=dict)
    t_first_us: int = 0
    t_last_us: int = 0
    t_from_us: int = 0
    t_to_us: int = 0

    # ------------------------------------------------------------ construction
    @staticmethod
    def parse(incident_events: Iterable[Envelope], context: Iterable[Envelope], lib: SignatureLibrary,
              meta: Mapping[str, Any] | None = None) -> IncidentData:
        """Split envelopes into alarms and context series."""
        meta = dict(meta or {})
        topo = lib.topology
        ls = meta.get("load_sources", DEFAULT_LOAD_SOURCES)
        load_sources = None if ls is None else frozenset(ls)
        ctx = sorted(context, key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
        inc = sorted(incident_events, key=lambda e: (e.t_aligned_us, e.source_id, e.seq))
        residuals: dict[str, list[tuple[int, float, float, float]]] = defaultdict(list)
        thermal: dict[str, dict[str, list[tuple[int, float]]]] = defaultdict(lambda: defaultdict(list))
        power: dict[str, list[tuple[int, float]]] = defaultdict(list)
        loads: dict[str, list[tuple[int, float]]] = defaultdict(list)
        preds: dict[str, list[tuple[int, float, float, float]]] = defaultdict(list)
        modes: list[tuple[int, ModeChange]] = []
        source_nodes: dict[str, set[str]] = defaultdict(set)
        source_groups: dict[str, set[str]] = defaultdict(set)
        ctx_events: list[Envelope] = []
        for e in ctx:
            p, t = e.payload, e.t_aligned_us
            if isinstance(p, Residual):
                residuals[p.channel].append((t, float(p.value), float(p.sigma), float(p.whitened)))
            elif isinstance(p, ThermalReading):
                thermal[p.node][e.source_id].append((t, float(p.temp_c)))
                source_nodes[e.source_id].add(p.node)
            elif isinstance(p, PowerReading):
                power[p.channel].append((t, float(p.power_w)))
                source_groups[e.source_id].add(p.channel)
            elif isinstance(p, LoadCommand):
                if load_sources is None or e.source_id in load_sources:
                    loads[p.group].append((t, float(p.power_w)))
            elif isinstance(p, TwinPrediction):
                if p.horizon_s == 0.0:
                    preds[p.node].append((t, float(p.temp_c), float(p.band_lo_c), float(p.band_hi_c)))
            elif isinstance(p, ModeChange):
                modes.append((t, p))
            elif isinstance(p, Event):
                ctx_events.append(e)

        def norm(ch: str) -> str:
            if ch.startswith(("thermal.", "power.")):
                return ch
            if ch in topo.roles or ch in thermal:
                return f"thermal.{ch}"
            if ch in topo.load_groups or ch in power:
                return f"power.{ch}"
            if len(source_nodes.get(ch, ())) == 1 and not source_groups.get(ch):
                return f"thermal.{next(iter(source_nodes[ch]))}"
            if len(source_groups.get(ch, ())) == 1 and not source_nodes.get(ch):
                return f"power.{next(iter(source_groups[ch]))}"
            return ch

        alarms: list[Alarm] = []
        other: list[tuple[int, Event]] = []
        seen: set[tuple[str, int, int]] = set()
        inc_ids = {id(e) for e in inc}
        incident_meta: dict[str, Any] = {}
        for e in inc + ctx_events:
            p = e.payload
            if not isinstance(p, Event):
                continue
            key = (e.source_id, e.seq, e.t_aligned_us)
            if key in seen:
                continue
            seen.add(key)
            if p.code.startswith("INCIDENT_"):
                incident_meta.update(p.data)
                continue
            if p.code.startswith(("ANOM_", "PLAUS_")):
                if id(e) not in inc_ids:
                    continue          # alarms outside the incident are not evidence for it
                ch = norm(p.channel)
                if p.code.startswith("PLAUS_"):
                    cls = "plaus"
                elif ch.startswith("thermal."):
                    cls = "thermal"
                elif ch.startswith("power."):
                    cls = "power"
                else:
                    cls = "other"
                d = dict(p.data)
                alarms.append(Alarm(t_us=e.t_aligned_us, code=p.code, channel=ch, raw_channel=p.channel,
                                    cls=cls, direction=str(d.get("direction", "")), severity=p.severity,
                                    level=p.level or ("L0" if cls == "plaus" else "L3"),
                                    first_t_us=int(d.get("first_t_us", e.t_aligned_us)),
                                    message=p.message, data=d))
            else:
                other.append((e.t_aligned_us, p))
        alarms.sort(key=lambda a: (a.t_us, a.channel, a.code))
        other.sort(key=lambda x: (x[0], x[1].code))
        thr = lib.thresholds
        if alarms:
            t_first, t_last = alarms[0].t_us, alarms[-1].t_us
        else:
            ts = [e.t_aligned_us for e in inc] or [0]
            t_first, t_last = min(ts), max(ts)
        t_from = int(meta.get("t_from_us", t_first - round(thr.get("pre_window_s", 300.0) * 1e6)))
        t_to = int(meta.get("t_to_us", t_last + round(thr.get("post_window_s", 120.0) * 1e6)))
        if ctx and "t_to_us" not in meta:
            t_to = min(t_to, max(ctx[-1].t_aligned_us, t_last))
        return IncidentData(lib=lib, alarms=alarms, other_events=other,
                            residuals=_freeze(residuals, t_from, t_to),
                            thermal={n: _freeze(s, t_from, t_to) for n, s in sorted(thermal.items())},
                            power=_freeze(power, t_from, t_to), loads={k: v for k, v in sorted(loads.items())},
                            predictions=_freeze(preds, t_from, t_to), modes=modes,
                            incident_meta=incident_meta, t_first_us=t_first, t_last_us=t_last,
                            t_from_us=t_from, t_to_us=t_to)

    # ------------------------------------------------------------ helpers
    def anomaly_channels(self) -> list[str]:
        """Channels with at least one alarm, in first-alarm order."""
        out: list[str] = []
        for a in self.alarms:
            if a.channel not in out:
                out.append(a.channel)
        return out

    def alarms_on(self, channels: Iterable[str]) -> list[Alarm]:
        """Alarms whose channel is in ``channels``."""
        s = set(channels)
        return [a for a in self.alarms if a.channel in s]

    def z_series(self, channel: str, t0: int | None = None, t1: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        """(t_us, z) for a residual channel; z = whitened, or value/sigma if whitened is all zero."""
        rows = [r for r in self.residuals.get(channel, [])
                if (t0 is None or r[0] >= t0) and (t1 is None or r[0] <= t1)]
        if not rows:
            return np.zeros(0, dtype=np.int64), np.zeros(0)
        arr = np.array([(r[1], r[2], r[3]) for r in rows], dtype=float)
        t = np.array([r[0] for r in rows], dtype=np.int64)
        z = arr[:, 2]
        if not np.any(z):
            z = arr[:, 0] / np.where(arr[:, 1] > 0, arr[:, 1], 1.0)
        return t, z

    def value_series(self, channel: str, t0: int | None = None,
                     t1: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        """(t_us, raw residual value) for a residual channel."""
        rows = [r for r in self.residuals.get(channel, [])
                if (t0 is None or r[0] >= t0) and (t1 is None or r[0] <= t1)]
        return (np.array([r[0] for r in rows], dtype=np.int64), np.array([r[1] for r in rows], dtype=float))

    def commanded(self, group: str, t_us: int) -> float | None:
        """Latest commanded power for ``group`` at or before ``t_us``."""
        val = None
        for t, w in self.loads.get(group, []):
            if t <= t_us:
                val = w
            else:
                break
        return val

    def load_changes(self) -> list[tuple[int, str, float | None, float]]:
        """(t, group, old, new) for commanded load changes inside the window."""
        out = []
        for g, rows in self.loads.items():
            prev: float | None = None
            for t, w in rows:
                if prev is not None and abs(w - prev) > 1e-9 and self.t_from_us <= t <= self.t_to_us:
                    out.append((t, g, prev, w))
                prev = w
        return sorted(out)

    def max_severity(self) -> Severity:
        """Highest severity among incident alarms and other incident events."""
        sev = [a.severity for a in self.alarms] + [e.severity for t, e in self.other_events
                                                    if not e.code.startswith(_EXCLUDED_CODES)
                                                    and self.t_from_us <= t <= self.t_to_us]
        if not sev:
            return Severity.INFO
        return max(sev, key=SEVERITY_ORDER.index)


def _freeze(d: Mapping[str, list], t0: int, t1: int) -> dict[str, list]:
    return {k: [r for r in v if t0 <= r[0] <= t1] for k, v in sorted(d.items())}


_SENSOR_PLAUS_CODES = frozenset({"PLAUS_STUCK", "PLAUS_SEQ_GAP", "PLAUS_RANGE", "PLAUS_RATE"})


# ---------------------------------------------------------------- components
def split_components(data: IncidentData) -> list[list[str]]:
    """Partition alarmed channels into components that one fault could plausibly explain.

    Channels with sensor-fault plausibility codes (``PLAUS_STUCK``, ``PLAUS_SEQ_GAP``,
    ``PLAUS_RANGE``, ``PLAUS_RATE``) or cross-check disagreement against an independent
    source are separated so they are not merged into a power or thermal fault component.
    Multiple thermal channels that simultaneously disagree with independent sources in
    the same direction (e.g. a shared ADC reference drift) stay grouped together rather
    than shattering into isolated single-node ``probe_drift`` votes.

    Without power alarms, non-sensor channels stay in one component while sensor-flagged
    channels are split out. With power alarms, the main component holds the alarmed power
    channels, non-sensor thermal nodes in their load groups / electrically coupled set,
    and one-hop non-sensor neighbours that alarmed later in the same direction — except a
    ``structure`` hub node is not pulled into ``main`` when doing so would disconnect
    remaining co-moving non-sensor neighbours. Remaining non-sensor channels are grouped
    by conductive adjacency.
    """
    topo = data.lib.topology
    chans = data.anomaly_channels()
    if not chans:
        return []
    first: dict[str, Alarm] = {}
    for a in data.alarms:
        first.setdefault(a.channel, a)
    disagree = {x["node"] for x in cross_checks(data, chans) if not x["agree"]}
    plaus_chans = {a.channel for a in data.alarms if a.cls == "plaus" and a.code in _SENSOR_PLAUS_CODES}

    def is_sensor_flag(c: str) -> bool:
        if first[c].cls == "power":
            return False
        if c in plaus_chans:
            return True
        node = _node_of(c)
        return node is not None and node in disagree

    def split_sensor_chans(items: list[str]) -> list[list[str]]:
        out: list[list[str]] = []
        by_dir: dict[str, list[str]] = defaultdict(list)
        for c in items:
            if c in plaus_chans:
                out.append([c])
            else:
                by_dir[first[c].direction].append(c)
        for d in sorted(by_dir):
            out.append(by_dir[d])
        return out

    power = [c for c in chans if first[c].cls == "power"]
    if not power:
        sensor = [c for c in chans if is_sensor_flag(c)]
        if not sensor:
            return [chans]
        other = [c for c in chans if c not in sensor]
        comps: list[list[str]] = []
        if other:
            comps.append(other)
        comps.extend(split_sensor_chans(sensor))
        return comps

    groups = {first[c].group for c in power}
    coupled = set(topo.electrically_coupled)
    for g in groups:
        coupled.update(topo.load_groups.get(g or "", ()))
    main = list(power)
    for c in chans:
        node = _node_of(c)
        if node is not None and node in coupled and c not in main and not is_sensor_flag(c):
            main.append(c)
    main_nodes = {n for n in map(_node_of, main) if n is not None}
    other_chans_nodes = {
        _node_of(c) for c in chans
        if c not in main and first[c].cls == "thermal" and not is_sensor_flag(c)
    }
    for c in chans:
        a = first[c]
        node = a.node
        if c in main or node is None or a.cls != "thermal" or is_sensor_flag(c):
            continue
        if topo.role(node) == "structure":
            # Do not pull the star-graph hub into main if it bridges other co-moving nodes.
            unmerged_nbs = [
                nb for nb in topo.neighbours.get(node, ())
                if nb not in main_nodes and nb in other_chans_nodes
            ]
            if unmerged_nbs:
                continue
        for m in sorted(topo.neighbours.get(node, ())):
            ma = first.get(f"thermal.{m}")
            if m in main_nodes and ma is not None and a.t_us >= ma.t_us and a.direction == ma.direction:
                main.append(c)
                break
    comps = [main]
    remaining = [c for c in chans if c not in main]
    rem_sensor = [c for c in remaining if is_sensor_flag(c)]
    rem_other = [c for c in remaining if not is_sensor_flag(c)]
    while rem_other:
        seed = rem_other.pop(0)
        comp = [seed]
        changed = True
        while changed:
            changed = False
            for c in list(rem_other):
                if any(_adjacent(c, x, topo) for x in comp):
                    comp.append(c)
                    rem_other.remove(c)
                    changed = True
        comps.append(comp)
    comps.extend(split_sensor_chans(rem_sensor))
    return comps


def _node_of(ch: str) -> str | None:
    """Node of a thermal channel; a secondary-source channel ``thermal.<node>@<src>`` maps to ``<node>``."""
    return base_channel(ch).split(".", 1)[1] if ch.startswith("thermal.") else None


def _adjacent(a: str, b: str, topo: Any) -> bool:
    na, nb = _node_of(a), _node_of(b)
    if na is None or nb is None:
        return False
    return na == nb or nb in topo.neighbours.get(na, ())


# ---------------------------------------------------------------- features
@dataclass(frozen=True)
class FeatureResult:
    """Feature vector of one component plus notes on how each value was obtained."""

    channels: tuple[str, ...]
    values: dict[str, str]
    notes: dict[str, str]
    primary_channel: str | None


def _dir_value(dirs: set[str]) -> str:
    dirs = {d for d in dirs if d in "+-" and d}
    if not dirs:
        return "none"
    if dirs == {"+"}:
        return "pos"
    if dirs == {"-"}:
        return "neg"
    return "mixed"


def extract_features(data: IncidentData, channels: Iterable[str] | None = None) -> FeatureResult:
    """Compute the discrete feature vector for the alarms on ``channels`` (default: all)."""
    lib, topo, thr = data.lib, data.lib.topology, data.lib.thresholds
    chans = list(channels) if channels is not None else data.anomaly_channels()
    alarms = data.alarms_on(chans)
    anom = [a for a in alarms if a.code.startswith("ANOM_")]
    p_al = [a for a in anom if a.cls == "power"]
    t_al = [a for a in anom if a.cls == "thermal"]
    pl_al = [a for a in alarms if a.cls == "plaus"]
    f: dict[str, str] = {}
    notes: dict[str, str] = {}
    t_end = data.t_to_us

    # power direction / magnitude
    f["power_dir"] = _dir_value({a.direction for a in p_al})
    if not p_al:
        f["power_mag"] = "na"
    else:
        mags = []
        for g in sorted({a.group for a in p_al if a.group}):
            a0 = min((a for a in p_al if a.group == g), key=lambda a: a.t_us)
            onset = min(a0.first_t_us, a0.t_us)
            _, v = data.value_series(f"power.{g}", onset, t_end)
            mean = float(np.mean(v)) if v.size else float(a0.data.get("bin_mean", float("nan")))
            cmd = data.commanded(g, a0.t_us)
            if cmd is not None and cmd > 0 and math.isfinite(mean):
                rel = abs(mean) / cmd
                mags.append("small" if rel < thr.get("power_small_rel", 0.12) else "large")
                notes[f"power.{g}"] = f"mean residual {mean:+.3g} W vs commanded {cmd:.3g} W ({100 * rel:.0f} %)"
            elif math.isfinite(mean):
                mags.append("small" if abs(mean) < thr.get("power_small_abs_w", 0.6) else "large")
                notes[f"power.{g}"] = f"mean residual {mean:+.3g} W (no commanded value)"
            else:
                mags.append("large")
        f["power_mag"] = "large" if "large" in mags else "small"

    f["thermal_dir"] = _dir_value({a.direction for a in t_al})

    # order
    if p_al and t_al:
        dt = (t_al[0].t_us - p_al[0].t_us) / 1e6
        sim = thr.get("simultaneous_s", 3.0)
        f["order"] = "simultaneous" if abs(dt) <= sim else ("power_first" if dt > 0 else "thermal_first")
        notes["order"] = f"first thermal alarm {dt:+.1f} s after first power alarm"
    else:
        f["order"] = "na"

    # spread / role
    t_nodes: list[str] = []
    for a in t_al:
        if a.node and a.node not in t_nodes:
            t_nodes.append(a.node)
    n = len(t_nodes)
    few = int(thr.get("spread_few_max", 3))
    f["thermal_spread"] = "none" if n == 0 else "single" if n == 1 else "few" if n <= few else "many"
    if n:
        roles = Counter(topo.role(x) for x in t_nodes)
        best = max(roles.values())
        cands = [topo.role(x) for x in t_nodes if roles[topo.role(x)] == best]
        role = cands[0]
        f["primary_role"] = role if role in lib.features["primary_role"].values else "load"
    else:
        f["primary_role"] = "na"

    # thermal on fired bus
    if p_al and t_nodes:
        bus_nodes: set[str] = set()
        for a in p_al:
            bus_nodes.update(topo.load_groups.get(a.group or "", ()))
        k = sum(1 for x in t_nodes if x in bus_nodes)
        f["thermal_on_fired_bus"] = "yes" if 2 * k >= len(t_nodes) else "no"
        notes["thermal_on_fired_bus"] = f"{k}/{len(t_nodes)} alarmed nodes in load groups of alarmed power"
    else:
        f["thermal_on_fired_bus"] = "na"

    # primary thermal channel
    primary: str | None = None
    prim_alarm: Alarm | None = None
    if t_al:
        prim_alarm = t_al[0]
        primary = prim_alarm.channel
    else:
        for a in pl_al:
            if a.node:
                prim_alarm, primary = a, a.channel
                break

    # neighbour co-movement
    f["neighbour_comove"] = "na"
    if primary is not None and prim_alarm is not None:
        node = _node_of(primary) or primary.split(".", 1)[1]
        onset = min(prim_alarm.first_t_us, prim_alarm.t_us)
        _, zp = data.z_series(primary, onset, t_end)
        sign = {"+": 1.0, "-": -1.0}.get(prim_alarm.direction, float(np.sign(np.mean(zp))) if zp.size else 0.0)
        seen_any, comove = False, []
        all_first = {}
        for a in data.alarms:
            if a.cls == "thermal":
                all_first.setdefault(a.node, a)
        for m in sorted(topo.neighbours.get(node, ())):
            ma = all_first.get(m)
            if ma is not None:
                seen_any = True
                if {"+": 1.0, "-": -1.0}.get(ma.direction, 0.0) == sign:
                    comove.append(m)
                continue
            _, z = data.z_series(f"thermal.{m}", onset, t_end)
            if z.size:
                seen_any = True
                if sign != 0 and sign * float(np.mean(z)) >= thr.get("comove_z", 1.5):
                    comove.append(m)
        if seen_any:
            f["neighbour_comove"] = "yes" if comove else "no"
            notes["neighbour_comove"] = f"co-moving neighbours of {node}: {', '.join(comove) or 'none'}"

    # cross-check between independent sources on alarmed nodes
    f["cross_check"] = "na"
    xc = cross_checks(data, chans)
    if xc:
        f["cross_check"] = "disagree" if any(not r["agree"] for r in xc) else "agree"

    # trend of the primary thermal residual
    f["thermal_trend"] = "na"
    if t_al:
        onset = min(t_al[0].first_t_us, t_al[0].t_us)
        tt, v = data.value_series(t_al[0].channel, onset, t_end)
        f["thermal_trend"], notes["thermal_trend"] = _trend(tt, v, t_al[0].direction, thr)

    # plausibility
    if pl_al:
        cnt = Counter(a.code[6:].lower() for a in pl_al)
        f["plaus"] = min(cnt, key=lambda c: (-cnt[c], _PLAUS_PRIORITY.get(c, 9), c))
        if f["plaus"] not in lib.features["plaus"].values:
            f["plaus"] = "range"
    else:
        f["plaus"] = "none"

    # noise: max rolling robust scatter (bursts) and min rolling RMS scatter (stuck / flat-lined)
    # Both are relative to the channel's own scatter before the incident (when there is enough of it),
    # so the feature does not depend on how well the producer's residual sigma is calibrated.
    ratio, low = 0.0, math.inf
    hi_ch = lo_ch = ""
    for c in chans:
        if c in data.residuals:
            ch_al = [a for a in alarms if a.channel == c]
            onset = min(min(a.first_t_us, a.t_us) for a in ch_al) if ch_al else data.t_first_us
            ref = _reference_scatter(data, c, min(onset, data.t_first_us) - round(30e6))
            _, z = data.z_series(c, data.t_first_us - round(30e6), t_end)
            r_hi = _rolling_noise(z) / ref
            if r_hi > ratio:
                ratio, hi_ch = r_hi, c
            _, z2 = data.z_series(c, onset, t_end)
            r_lo = _rolling_rms(z2) / ref
            if r_lo < low:
                low, lo_ch = r_lo, c
    if ratio > thr.get("noise_ratio_high", 2.5):
        f["noise"] = "high"
    elif low < thr.get("noise_ratio_low", 0.2):
        f["noise"] = "low"
    else:
        f["noise"] = "normal"
    notes["noise"] = (f"rolling scatter of residual differences vs pre-incident: max robust {ratio:.2f}"
                      f"{f' ({hi_ch})' if hi_ch else ''}, min RMS "
                      f"{low if math.isfinite(low) else float('nan'):.2f}{f' ({lo_ch})' if lo_ch else ''} "
                      f"(in-control ~1)")

    f["load_change"] = "changed" if data.load_changes() else "none"

    for k in FEATURE_NAMES:
        assert f[k] in lib.features[k].values, (k, f[k])
    return FeatureResult(channels=tuple(chans), values={k: f[k] for k in FEATURE_NAMES}, notes=notes,
                         primary_channel=primary)


def cross_checks(data: IncidentData, channels: Iterable[str]) -> list[dict[str, Any]]:
    """Compare independent sources on each alarmed thermal node over the late part of the window."""
    tol = data.lib.thresholds.get("cross_check_tol_c", 2.5)
    out = []
    nodes = []
    for c in channels:
        nd = _node_of(c)
        if nd and nd not in nodes:
            nodes.append(nd)
    for nd in nodes:
        srcs = data.thermal.get(nd, {})
        if len(srcs) < 2:
            continue
        al = [a for a in data.alarms if a.node == nd]
        t0 = min(min(a.first_t_us, a.t_us) for a in al) if al else data.t_first_us
        t_late = t0 + int(0.75 * (data.t_to_us - t0))
        means = {}
        last_t = {}
        for s, rows in sorted(srcs.items()):
            vals = [v for t, v in rows if t >= t_late]
            if vals:
                means[s] = float(np.mean(vals))
                last_t[s] = max(t for t, _ in rows)
        if len(means) < 2:
            continue
        ordered = sorted(means.items(), key=lambda kv: (-len(srcs[kv[0]]), kv[0]))
        (s_a, m_a) = ordered[0]
        (s_b, m_b) = max(ordered[1:], key=lambda kv: (abs(kv[1] - m_a), kv[0]))
        diff = abs(m_a - m_b)
        out.append({"node": nd, "source_a": s_a, "value_a": m_a, "source_b": s_b, "value_b": m_b,
                    "diff": diff, "tol": tol, "agree": diff <= tol, "t_from_us": t_late,
                    "t_to_us": data.t_to_us})
    return out


def _trend(t: np.ndarray, v: np.ndarray, direction: str, thr: Mapping[str, float]) -> tuple[str, str]:
    n_min = int(thr.get("min_trend_samples", 8))
    if v.size < n_min:
        return "na", f"{v.size} residual samples since onset"
    sign = -1.0 if direction == "-" else 1.0
    s = sign * v
    w = max(1, v.size // 20)
    if w > 1:
        s = np.convolve(s, np.ones(w) / w, mode="valid")
        t = t[w - 1:]
    peak = float(np.max(s))
    if peak <= 0:
        return "na", "residual never left zero in alarm direction"
    ts = (t - t[0]) / 1e6
    dur = float(ts[-1]) if ts[-1] > 0 else 1.0
    i50 = int(np.argmax(s >= 0.5 * peak))
    if ts[i50] <= thr.get("step_frac", 0.15) * dur:
        return "step", f"50 % of peak after {ts[i50]:.1f} s of {dur:.1f} s"
    mid = ts[-1] / 2
    a, b = ts <= mid, ts >= mid
    if a.sum() < 3 or b.sum() < 3:
        return "na", "too few samples for slope"
    s1 = float(np.polyfit(ts[a], s[a], 1)[0])
    s2 = float(np.polyfit(ts[b], s[b], 1)[0])
    if s1 <= 0:
        return "linear", f"early slope {s1:.3g}/s, late slope {s2:.3g}/s"
    ratio = s2 / s1
    kind = "saturating" if ratio < thr.get("saturating_ratio", 0.45) else "linear"
    return kind, f"late/early slope ratio {ratio:.2f}"


def _trimmed_scale(d: np.ndarray, axis: int | None = None) -> np.ndarray | float:
    """Scale of first differences ``d`` -> sigma of the underlying series (normal-consistent).

    RMS of the 90 % smallest ``|d|``, divided by the truncated-normal factor and sqrt(2). Unlike the
    median of ``|d|``, it does not jump by a whole quantisation step on quantised probe data
    (0.0625 degC LSB at ~1.3 LSB noise), and the largest 10 % (a single glitch) do not dominate.
    """
    a = np.sort(np.abs(d), axis=-1 if axis is None else axis)
    n = a.shape[-1]
    k = max(1, math.ceil(0.9 * n))
    q = a[..., :k]
    return np.sqrt(np.mean(q * q, axis=-1)) / _TRIM_RMS_FACTOR / math.sqrt(2)


_TRIM_RMS_FACTOR = math.sqrt(1.0 - 2.0 * 1.6448536269514722 * 0.10313564037537128 / 0.9)


def _reference_scatter(data: IncidentData, channel: str, t_end_us: int, min_samples: int = 60) -> float:
    """Scatter (see :func:`_trimmed_scale`) of z before ``t_end_us`` (1.0 if too few samples)."""
    _, z = data.z_series(channel, data.t_from_us, t_end_us)
    if z.size < min_samples:
        return 1.0
    ref = float(_trimmed_scale(np.diff(z)))
    return ref if ref > 0.0 else 1.0


def _rolling_noise(z: np.ndarray, win: int = 30) -> float:
    if z.size < 6:
        return 0.0
    d = np.diff(z)
    if d.size <= win:
        return float(_trimmed_scale(d))
    sw = np.lib.stride_tricks.sliding_window_view(d, win)[::max(1, win // 3)]
    return float(np.max(_trimmed_scale(sw, axis=1)))


def _rolling_rms(z: np.ndarray, win: int = 30) -> float:
    """Minimum over windows of RMS(first differences)/sqrt(2); ~0 for a flat-lined channel."""
    if z.size < 6:
        return math.inf
    d = np.diff(z)
    if d.size <= win:
        return float(np.sqrt(np.mean(d * d) / 2))
    sw = np.lib.stride_tricks.sliding_window_view(d, win)[::max(1, win // 3)]
    return float(np.min(np.sqrt(np.mean(sw * sw, axis=1) / 2)))
