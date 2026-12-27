"""The ZVEZDA processing pipeline (SIM): plant -> onboard -> ground, driven by message time only.

Order of the stages (each one pure and deterministic given seed + scenario + commands)::

    Plant sensors ─┐
    heartbeat ─────┼─▶ Supervisor (onboard, L2) ──▶ TwinStage ─▶ AnomalyStage ─▶ IncidentCorrelator ─▶ AutopsyService
    TcService ─────┘        ▲                                         │
                            └ ─ ─ ground L0 events (optional, next step) ┘

The supervisor runs its own onboard L0 checks per (node, source). Feeding the ground anomaly
stage's L0 events back to it is optional (``ground_l0_feedback``) and off by default. Ground
channels are per source (``thermal.<node>`` = primary probe, ``thermal.<node>@<short_source>``
for any other source, e.g. ``thermal.battery@ir_array``) and every plausibility event carries
``data["source_id"]``; the supervisor's own keys are ``thermal.<node>@<full source id>``.

Thermal sources: both the probes and the IR array feed the twin and the anomaly engine; each
(node, source) pair is its own residual / plausibility channel, and only the primary probe
initialises or nudges the twin state. Loads: the twin and the autopsy apply only the
supervisor's ``LoadCommand`` (what was actually applied), never blocked or clamped requests.

* **Onboard** (:class:`Pipeline`): the plant, the supervisor (the only authority over loads) and the
  telecommand service. Their envelopes are the *inputs* of the ground segment.
* **Ground** (:class:`GroundSegment`): twin, anomaly engine, incident correlator, autopsy. Its outputs
  depend only on the ordered input stream, so replaying a recording through a fresh
  :class:`GroundSegment` reproduces them exactly (ZV-SYS-003).

Every envelope (inputs and outputs, pre-roll included) is written to an MCAP recording when a
path is given. Time: 100 ms physics steps, ``t_aligned_us = step * 100_000`` from 0 at run start.
The first ``preroll_s`` seconds are a nominal warm-up that arms the anomaly detectors;
scenario times are relative to the end of the pre-roll.
"""
from __future__ import annotations

import dataclasses
from collections import deque
from collections.abc import Iterable, Mapping
from pathlib import Path
from typing import Any

from zvezda.anomaly import DEFAULT_PLAUSIBILITY, AnomalyStage, IncidentCorrelator
from zvezda.autopsy import Autopsy, IncidentReport, Topology
from zvezda.fdir import Supervisor
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    IncidentNotice,
    LoadCommand,
    Mode,
    ModeChange,
    PowerReading,
    Residual,
    Severity,
    SourceKind,
    Stage,
    ThermalReading,
    TwinPrediction,
)
from zvezda.record import Recorder, config_hash, git_sha
from zvezda.sim.plant import PLANT_YAML, REPO_ROOT, SPACECRAFT_YAML, STEP_US, Plant
from zvezda.sim.scenario import Scenario
from zvezda.tc import TcService
from zvezda.twin import PowerModel, ThermalNetwork, TwinStage, base_channel, short_source

GROUND_SOURCES = ("ground.twin", "ground.anomaly", "ground.incident", "ground.autopsy")
HEARTBEAT_SOURCE = "ground.heartbeat"
TRUTH_SOURCE = "sim.truth"
IR_SOURCE = "sim.ir_array"
AUTOPSY_SOURCE = "ground.autopsy"

#: Correlator: fault-injection markers (ground truth) never join incidents; onboard FDIR reactions
#: join the incident of their channel but never open one (see IncidentCorrelator).
CORRELATOR_IGNORE_PREFIXES = ("INCIDENT_", "FAULT_")
CORRELATOR_ATTACH_PREFIXES = ("FDIR_",)
SUPERVISOR_SOURCE = "onboard.supervisor"

CONFIG_FILES = (
    SPACECRAFT_YAML, PLANT_YAML,
    REPO_ROOT / "config" / "fdir" / "supervisor.yaml", REPO_ROOT / "config" / "fdir" / "modes.yaml",
    REPO_ROOT / "config" / "fdir" / "tc.yaml", REPO_ROOT / "config" / "autopsy" / "signatures.yaml",
)

#: Twin settings for the pipeline: predictions at 2 Hz per node (decimation 5 of the 10 Hz steps).
TWIN_OVERRIDES: dict[str, Any] = {"decimation": 5, "assim_gain_per_s": 1.0 / 3600.0}


def is_ground_output(env: Envelope) -> bool:
    """True for envelopes produced by the ground stages (not inputs to them)."""
    return env.source_id in GROUND_SOURCES


# ===================================================================== autopsy service
class AutopsyService(Stage):
    """Builds and refreshes autopsy reports on INCIDENT_OPEN / UPDATE / CLOSE; emits IncidentNotice.

    Keeps a bounded context ring (``context_s``, default 20 min) of the telemetry the autopsy needs.
    Ground truth (reveal only) comes from FAULT_INJECTED / FAULT_CLEARED events in the stream and
    the "naive limit alarm" time from ``sim.truth`` limit-crossing housekeeping, so the service is a
    pure function of the stream and replays identically.
    """

    def __init__(self, spacecraft: str | Path = SPACECRAFT_YAML, *, autopsy: Autopsy | None = None,
                 meta: Mapping[str, Any] | None = None, context_s: float = 1200.0,
                 update_min_s: float = 15.0) -> None:
        self.autopsy = autopsy or Autopsy()
        self.topology = Topology.from_thermal_yaml(spacecraft, base=self.autopsy.lib.topology)
        net = ThermalNetwork.from_yaml(spacecraft)
        self.limits = {n.id: n.limit_c for n in net.nodes}
        self.group_nodes = {g.id: list(g.nodes) for g in PowerModel.from_yaml(spacecraft).groups.values()}
        self.meta = dict(meta or {})
        self.context_us = round(context_s * 1e6)
        self.update_min_us = round(update_min_s * 1e6)
        self.pre_us = round(float(self.autopsy.lib.thresholds.get("pre_window_s", 300.0)) * 1e6)
        self.reset()

    def reset(self) -> None:
        self._ctx: deque[Envelope] = deque()
        self._alarms: dict[str, Envelope] = {}
        self._loads: dict[str, list[Envelope]] = {}
        self._faults: list[dict[str, Any]] = []
        self._crossings: list[tuple[int, str]] = []
        self._last_build: dict[str, int] = {}
        self._seq = 0
        self.reports: dict[str, IncidentReport] = {}
        self.summaries: dict[str, dict[str, Any]] = {}
        self.closed: set[str] = set()
        self.builds = 0

    # ------------------------------------------------------------------ stream
    def _keep(self, env: Envelope) -> bool:
        p = env.payload
        if isinstance(p, (Residual, ThermalReading, PowerReading, ModeChange)):
            return True
        if isinstance(p, TwinPrediction):
            return p.horizon_s == 0.0
        if isinstance(p, Event):
            return p.code.startswith(("FDIR_", "FAULT_"))
        return False

    def process(self, env: Envelope) -> list[Envelope]:
        t = env.t_aligned_us
        p = env.payload
        if isinstance(p, LoadCommand):
            if env.source_id == SUPERVISOR_SOURCE:
                rows = self._loads.setdefault(p.group, [])
                rows.append(env)
                cutoff = t - self.context_us
                while len(rows) > 1 and rows[1].t_aligned_us < cutoff:
                    rows.pop(0)
        elif self._keep(env):
            self._ctx.append(env)
        while self._ctx and self._ctx[0].t_aligned_us < t - self.context_us:
            self._ctx.popleft()
        if isinstance(p, Housekeeping) and env.source_id == TRUTH_SOURCE:
            for k in p.params:
                if k.startswith("limit_cross."):
                    self._crossings.append((t, k[len("limit_cross."):]))
            return []
        if not isinstance(p, Event):
            return []
        if p.code.startswith(("ANOM_", "PLAUS_")):
            self._alarms[f"{env.source_id}:{env.seq}"] = env
            if len(self._alarms) > 5000:
                cutoff = t - self.context_us
                self._alarms = {k: v for k, v in self._alarms.items() if v.t_aligned_us >= cutoff}
            return []
        if p.code == "FAULT_INJECTED":
            d = dict(p.data)
            self._faults.append({"fault": str(d.get("fault", "")), "target": str(d.get("target", "")),
                                 "magnitude": d.get("magnitude"), "t_on_us": t, "t_off_us": None})
            return []
        if p.code == "FAULT_CLEARED":
            name = str(p.data.get("fault", ""))
            for f in self._faults:
                if f["t_off_us"] is None and (name in ("all", "*") or f["fault"] == name):
                    f["t_off_us"] = t
            return []
        if p.code in ("INCIDENT_OPEN", "INCIDENT_UPDATE", "INCIDENT_CLOSE"):
            iid = str(p.data.get("incident_id", ""))
            last = self._last_build.get(iid)
            if p.code == "INCIDENT_UPDATE" and last is not None and t - last < self.update_min_us:
                return []
            return self._build(t, p)
        return []

    # ------------------------------------------------------------------ reports
    def _ground_truth(self, t_from: int, t_to: int) -> list[dict[str, Any]]:
        out = []
        for f in self._faults:
            if f["t_on_us"] <= t_to and (f["t_off_us"] is None or f["t_off_us"] >= t_from):
                g = {"fault": f["fault"]}
                if f["target"]:
                    g["target"] = f["target"]
                if f["magnitude"] is not None:
                    g["magnitude"] = f["magnitude"]
                out.append(g)
        return out

    def _limit_info(self, data: Mapping[str, Any], t_to: int) -> tuple[int | None, float | None, str]:
        nodes: list[str] = []
        for ch in map(base_channel, data.get("channels", [])):
            if ch.startswith("thermal."):
                nodes.append(ch.split(".", 1)[1])
            elif ch.startswith("power."):
                nodes += self.group_nodes.get(ch.split(".", 1)[1], [])
            elif ch.startswith("sim.probe."):
                nodes.append(ch[len("sim.probe."):])
        nodes = [n for i, n in enumerate(nodes) if n in self.limits and n not in nodes[:i]]
        if not nodes:
            return None, None, ""
        t_first = int(data.get("first_t_us", t_to))
        cross = [(tc, n) for tc, n in self._crossings if n in nodes and tc >= t_first - self.pre_us]
        if cross:
            tc, n = min(cross)
            return tc, self.limits[n], f"thermal.{n}"
        return None, self.limits[nodes[0]], f"thermal.{nodes[0]}"

    def _build(self, t: int, ev: Event) -> list[Envelope]:
        d = ev.data
        iid = str(d.get("incident_id", ""))
        inc_events = [self._alarms[k] for k in d.get("event_ids", []) if k in self._alarms]
        closing = ev.code == "INCIDENT_CLOSE"
        t_to = int(d.get("t_close_us", t)) if closing else t
        t_first = int(d.get("first_t_us", t))
        t_from = t_first - self.pre_us
        ctx = [e for e in self._ctx if t_from <= e.t_aligned_us <= t_to]
        # load commands in the window, plus the latest one per group before it ("commanded" is known)
        for _g, rows in sorted(self._loads.items()):
            prior = [e for e in rows if e.t_aligned_us < t_from]
            ctx += prior[-1:] + [e for e in rows if t_from <= e.t_aligned_us <= t_to]
        t_cross, limit_c, limit_ch = self._limit_info(d, t_to)
        meta: dict[str, Any] = dict(self.meta)
        mode = Mode.NOMINAL.value
        for e in self._ctx:
            if isinstance(e.payload, ModeChange) and e.t_aligned_us <= t_first:
                mode = e.payload.to_mode.value
        meta.update({"incident_id": iid, "t_to_us": t_to, "t_limit_cross_us": t_cross, "limit_c": limit_c,
                     "limit_channel": limit_ch, "mode": mode, "topology": self.topology,
                     "ground_truth": self._ground_truth(t_from, t_to) or None, "reveal": True})
        report = self.autopsy.build(inc_events, ctx, meta)
        self.builds += 1
        self._last_build[iid] = t
        self.reports[iid] = report
        if closing:
            self.closed.add(iid)
        sev = Severity(report.severity) if report.severity in Severity.__members__ else ev.severity
        self.summaries[iid] = {"incident_id": iid, "title": report.title, "severity": sev.value,
                               "t_us": int(report.t0_us), "status": "CLOSED" if iid in self.closed else "OPEN",
                               "top": report.top.fault, "top_prob": round(report.top.prob, 4)}
        self._seq += 1
        return [Envelope(source_id=AUTOPSY_SOURCE, kind=SourceKind.GROUND, seq=self._seq, t_aligned_us=t,
                         payload=IncidentNotice(incident_id=iid, title=report.title, severity=sev))]

    def get(self, incident_id: str, reveal: bool = False) -> dict[str, Any] | None:
        """``GET /api/incidents/{id}`` body: ``{"report": dict, "markdown": str}``."""
        r = self.reports.get(incident_id)
        if r is None:
            return None
        if not reveal:
            r = hide_ground_truth(r)
        return {"report": r.to_dict(), "markdown": r.to_markdown()}


def hide_ground_truth(r: IncidentReport) -> IncidentReport:
    """Copy of a report without ground truth and fault-injection timeline items."""
    return dataclasses.replace(r, ground_truth=None, ground_truth_labels=None,
                               timeline=[x for x in r.timeline if x.get("kind") != "fault"])


# ===================================================================== ground segment
def subsystem_map(net: ThermalNetwork, power: PowerModel) -> dict[str, str]:
    """Channel / source id -> subsystem, from ``NodeSpec.subsystem`` (events carry these)."""
    m: dict[str, str] = {}
    for n in net.nodes:
        m[f"thermal.{n.id}"] = n.subsystem
        m[f"thermal.{n.id}@{short_source(IR_SOURCE)}"] = n.subsystem
        m[f"sim.probe.{n.id}"] = n.subsystem
    for g in power.groups:
        m[f"power.{g}"] = "power"
        m[f"sim.power.{g}"] = "power"
    m[IR_SOURCE] = "thermal"
    return m


def subsystem_edges(net: ThermalNetwork, power: PowerModel) -> list[tuple[str, str]]:
    """Subsystem graph: conductive links between nodes of different subsystems, and power -> load subsystems."""
    sub = {n.id: n.subsystem for n in net.nodes}
    edges: set[tuple[str, str]] = {("power", "thermal"), ("thermal", "structure")}
    for lk in net.links:
        a, b = sub[lk.a], sub[lk.b]
        if a != b:
            edges.add(tuple(sorted((a, b))))  # type: ignore[arg-type]
    for g in power.groups.values():
        for nid in g.nodes:
            if sub.get(nid, "power") != "power":
                edges.add(tuple(sorted(("power", sub[nid]))))  # type: ignore[arg-type]
    return sorted(edges)


#: Residual detector settings for thermal channels (root cause and fix of the thermal false alarms).
#:
#: The open-loop twin differs from the plant by ~2 % in its parameters. That leaves a residual of
#: +-0.1..0.3 degC (+-0.5 degC on exterior nodes) that repeats every orbit (orbit-to-orbit correlation
#: 0.96-1.00 in nominal SIM; the 60 s means of "this orbit - previous orbit" scatter by only ~0.015-0.03
#: degC), plus a slow common drift of ~0.02-0.1 degC per orbit while the twin and the plant settle,
#: against a 1 s sensor-noise scale of ~0.09 degC. Treated as noise, it gave ~50 false alarms/h;
#: the former fix multiplied sigma_e by 6 (12 on exterior nodes), i.e. raised every threshold 6-12x.
#: Now the deterministic part is modelled instead (see ``PeriodicBaseline`` / ``ResidualChannelConfig``):
#:
#: * ``baseline_period_s`` = orbit period: an orbit-periodic baseline (40-harmonic Fourier series +
#:   in-window linear drift) is fitted over one full orbit of warm-up and subtracted;
#: * ``baseline_settle_s``: the first 30 min (twin initial transient) are not used for the fit;
#: * ``mean_track_s`` = 30 min: gated (|z| < 3 and no detector in alarm) tracking of the slow drift;
#: * ``whitener_sigma_inflation`` 2: covers the remaining non-periodic model error (60 s means ~0.03 degC,
#:   ~0.3 sigma_e, which a CUSUM designed for 1-sigma steps would integrate into alarms).
#:
#: Cost: the detector warm-up is one orbit + 30 min (7200 s) instead of 30 min. Trade-off: a fault
#: growing slower than ~0.3 degC/h is partly followed by the mean tracking (detection floor).
#: Power residuals have no model error: defaults.
THERMAL_RESIDUAL: dict[str, Any] = {"baseline_settle_s": 1800.0, "mean_track_s": 1800.0,
                                    "whitener_sigma_inflation": 2.0}
#: Fallback without a usable orbit baseline (lab environment, or a short-warm-up preset): the former
#: model-error inflation of sigma_e (6, and 12 for nodes with an exterior surface).
LEGACY_THERMAL_RESIDUAL: dict[str, Any] = {"whitener_sigma_inflation": 6.0}
LEGACY_EXTERIOR_RESIDUAL: dict[str, Any] = {"whitener_sigma_inflation": 12.0}


def thermal_channels(net: ThermalNetwork) -> list[str]:
    """Every thermal residual channel of the pipeline: primary probes and the IR array's nodes."""
    out = [f"thermal.{n.id}" for n in net.nodes]
    return out + [f"thermal.{n.id}@{short_source(IR_SOURCE)}" for n in net.nodes]


def residual_config(net: ThermalNetwork, power: PowerModel, preset: Mapping[str, Any] | None = None
                    ) -> dict[str, dict[str, Any]]:
    """Per-channel residual detector config; ``preset`` (e.g. SHORT_WARMUP_PRESET) applies to every channel.

    Thermal channels get the orbit-periodic baseline (:data:`THERMAL_RESIDUAL`) when the environment
    has an orbit period and the preset does not shorten the warm-up (a preset with ``warmup`` and no
    ``baseline_period_s`` means "short warm-up": legacy inflation, whose ``whitener_sigma_inflation``
    a preset never lowers).
    """
    preset = dict(preset or {})
    period = float(getattr(net.environment, "period_s", 0.0) or 0.0)
    short = "warmup" in preset and "baseline_period_s" not in preset
    use_baseline = period > 0 and not short
    exterior = {f"thermal.{n.id}" for n in net.nodes if n.area_m2 > 0}
    out: dict[str, dict[str, Any]] = {}
    chans: list[tuple[str, dict[str, Any], bool]] = []
    for ch in thermal_channels(net):
        if use_baseline:
            chans.append((ch, {**THERMAL_RESIDUAL, "baseline_period_s": period}, False))
        else:
            base = LEGACY_EXTERIOR_RESIDUAL if base_channel(ch) in exterior else LEGACY_THERMAL_RESIDUAL
            chans.append((ch, dict(base), True))
    chans += [(f"power.{g}", {}, False) for g in power.groups]
    for ch, base, legacy in chans:
        cfg = dict(base)
        for k, v in preset.items():
            if k == "whitener_sigma_inflation" and legacy and k in cfg:
                cfg[k] = max(float(cfg[k]), float(v))
            else:
                cfg[k] = v
        out[ch] = cfg
    return out


def warmup_seconds(cfg: Any) -> float:
    """Message time a residual channel needs before it can detect (``ResidualChannelConfig``)."""
    w = cfg.warmup * cfg.period_s
    if cfg.baseline_period_s > 0:
        w = max(w, cfg.baseline_period_s + cfg.baseline_settle_s)
    return float(w)


class GroundSegment:
    """Twin -> anomaly -> correlator -> autopsy over the onboard envelope stream (pure)."""

    def __init__(self, spacecraft: str | Path = SPACECRAFT_YAML, *, anomaly_preset: Mapping[str, Any] | None = None,
                 meta: Mapping[str, Any] | None = None, twin_overrides: Mapping[str, Any] | None = None,
                 correlator_window_s: float = 300.0) -> None:
        kw = dict(TWIN_OVERRIDES)
        kw.update(twin_overrides or {})
        self.twin = TwinStage.from_yaml(spacecraft, **kw)
        net, power = self.twin.net, self.twin.power
        smap = subsystem_map(net, power)
        plaus: dict[str, Any] = {}
        for n in net.nodes:
            plaus[f"thermal.{n.id}"] = DEFAULT_PLAUSIBILITY["thermal"]
            plaus[f"thermal.{n.id}@{short_source(IR_SOURCE)}"] = DEFAULT_PLAUSIBILITY["thermal"]
        for g in power.groups:
            plaus[f"power.{g}"] = DEFAULT_PLAUSIBILITY["power"]
        self.anomaly = AnomalyStage(residual_config=residual_config(net, power, anomaly_preset),
                                    plausibility_config=plaus, subsystem_map=smap)
        self.correlator = IncidentCorrelator(window_s=correlator_window_s, edges=subsystem_edges(net, power),
                                             ignore_prefixes=CORRELATOR_IGNORE_PREFIXES,
                                             attach_prefixes=CORRELATOR_ATTACH_PREFIXES, channel_subsystems=smap)
        self.autopsy = AutopsyService(spacecraft, meta=meta)
        self.warmup_s = max(warmup_seconds(self.anomaly.config_for(ch))
                            for ch in residual_config(net, power, anomaly_preset))

    def reset(self) -> None:
        for s in (self.twin, self.anomaly, self.correlator, self.autopsy):
            s.reset()

    def process(self, env: Envelope) -> list[Envelope]:
        """Feed one onboard envelope; return the ground outputs it caused, in stream order."""
        tw = self.twin.process(env)
        an = self.anomaly.process(env)
        for x in tw:
            an += self.anomaly.process(x)
        co: list[Envelope] = []
        for x in (env, *tw, *an):
            co += self.correlator.process(x)
        au: list[Envelope] = []
        for x in (env, *tw, *an, *co):
            au += self.autopsy.process(x)
        return tw + an + co + au

    def flush(self, t_us: int) -> list[Envelope]:
        """End of run: last detector bins, then close open incidents (and build their final reports)."""
        an = self.anomaly.flush(t_us)
        co: list[Envelope] = []
        for x in an:
            co += self.correlator.process(x)
        co += self.correlator.flush(t_us)
        au: list[Envelope] = []
        for x in (*an, *co):
            au += self.autopsy.process(x)
        return an + co + au


# ===================================================================== pipeline
class Pipeline:
    """One SIM run: plant + onboard supervisor/TC + ground segment, stepped at 100 ms of message time.

    Args:
        seed: run seed (plant truth, noise).
        scenario: what to inject after the pre-roll (None = nominal, open-ended).
        preroll_s: nominal warm-up before the scenario starts; default = anomaly warm-up + 60 s.
        anomaly_preset: residual config overrides for every channel (e.g. ``SHORT_WARMUP_PRESET``).
        record_path: MCAP file to write (every envelope); None = no recording.
        run_id: label stored in the recording header and reports.
        open_ended: ignore the scenario duration (the live server's default nominal run).
        ground_l0_feedback: also give the ground L0 plausibility events to the supervisor (see module doc).
    """

    def __init__(self, seed: int = 1, scenario: Scenario | None = None, *, preroll_s: float | None = None,
                 anomaly_preset: Mapping[str, Any] | None = None, record_path: str | Path | None = None,
                 run_id: str = "", spacecraft: str | Path = SPACECRAFT_YAML, open_ended: bool = False,
                 ground_l0_feedback: bool = False) -> None:
        self.seed = int(seed)
        self.ground_l0_feedback = bool(ground_l0_feedback)
        self.open_ended = bool(open_ended)
        self.scenario = scenario
        self.run_id = run_id or f"{scenario.id if scenario else 'free'}-s{seed}"
        self.record_path = Path(record_path) if record_path else None
        self.config_hash = config_hash([p for p in CONFIG_FILES if Path(p).is_file()]
                                       + ([scenario.path] if scenario and scenario.path else []))
        self.git_sha = git_sha()
        meta = {"config_hash": self.config_hash, "git_sha": self.git_sha,
                "recording": self.record_path.name if self.record_path else ""}
        self.anomaly_preset = dict(anomaly_preset) if anomaly_preset else None
        self.ground = GroundSegment(spacecraft, anomaly_preset=self.anomaly_preset, meta=meta)
        self.preroll_s = float(self.ground.warmup_s + 60.0 if preroll_s is None else preroll_s)
        self.preroll_us = round(self.preroll_s * 1e6)
        self.plant = Plant(self.seed, spacecraft)
        self.supervisor = Supervisor.from_config(spacecraft)
        self.tc = TcService(self.supervisor)
        self.step_idx = 0
        self.t_us = 0
        self.heartbeat = True
        self._hb_seq = 0
        self._feedback: list[Envelope] = []
        self._pending: list[tuple[str, dict[str, Any]]] = []
        self._timed: list[tuple[int, int, str, dict[str, Any]]] = []   # (t_us, order, action, args)
        self._order = 0
        self.events: list[Envelope] = []        # every Event / ModeChange / IncidentNotice / TcReport
        self.detections: list[Envelope] = []    # ANOM_/PLAUS_ events
        self.finished = False
        if scenario is not None:
            for ev in scenario.events:
                self.schedule(self.preroll_us + round(ev.t_s * 1e6), ev.action, dict(ev.args))
        self.recorder: Recorder | None = None
        if self.record_path is not None:
            self.record_path.parent.mkdir(parents=True, exist_ok=True)
            self.recorder = Recorder(self.record_path, {
                "seed": self.seed, "scenario": scenario.id if scenario else "", "config_hash": self.config_hash,
                "run_id": self.run_id, "recording": self.record_path.name, "preroll_s": self.preroll_s,
                "anomaly_preset": self.anomaly_preset or {}, "created_by": "zvezda.pipeline"})
        self._boot = True

    # ------------------------------------------------------------------ time
    @property
    def live_t_s(self) -> float:
        """Seconds since the end of the pre-roll (negative during it)."""
        return (self.t_us - self.preroll_us) / 1e6

    @property
    def end_us(self) -> int | None:
        """Message time at which the scenario ends (None = open-ended)."""
        if self.scenario is None or self.open_ended:
            return None
        return self.preroll_us + round(self.scenario.duration_s * 1e6)

    @property
    def in_preroll(self) -> bool:
        return self.t_us < self.preroll_us

    @property
    def mode(self) -> Mode:
        return self.supervisor.mode

    # ------------------------------------------------------------------ commands
    def schedule(self, t_us: int, action: str, args: dict[str, Any]) -> None:
        """Run ``action`` (see :meth:`submit`) at message time ``t_us``."""
        self._order += 1
        self._timed.append((t_us, self._order, action, args))
        self._timed.sort(key=lambda x: (x[0], x[1]))

    def submit(self, action: str, args: Mapping[str, Any]) -> None:
        """Queue an operator action for the next step: ``tc`` / ``inject`` / ``clear`` / ``set_load``."""
        self._pending.append((action, dict(args)))

    def submit_tc_now(self, command: str, args: Mapping[str, Any] | None, step: str = "execute"
                      ) -> tuple[int, list[Envelope]]:
        """Run a telecommand at the current message time (between steps) and process its envelopes."""
        tc_id, envs = self.tc.submit(command, dict(args or {}), self.t_us, step)
        envs = self._process_onboard(envs)
        return tc_id, envs

    def _run_action(self, action: str, args: dict[str, Any], t: int) -> list[Envelope]:
        if action == "tc":
            _, envs = self.tc.submit(str(args["command"]), dict(args.get("args") or {}), t,
                                     str(args.get("step", "execute")))
            return envs
        if action == "inject":
            fargs = {"fault": str(args["fault"]), "target": str(args.get("target", "")),
                     "magnitude": float(args.get("magnitude", 0.0))}
            _, envs = self.tc.submit("FAULT_INJECT", fargs, t, "execute")
            dur = args.get("duration_s")
            if dur:
                self.schedule(t + round(float(dur) * 1e6), "clear", {"fault": fargs["fault"]})
            return envs
        if action == "clear":
            _, envs = self.tc.submit("FAULT_CLEAR", {"fault": str(args["fault"])}, t, "execute")
            return envs
        if action == "set_load":
            _, envs = self.tc.submit("SET_LOAD", {"group": str(args["group"]), "power_w": float(args["power_w"])},
                                     t, "execute")
            return envs
        raise ValueError(f"unknown action {action!r}")

    # ------------------------------------------------------------------ stepping
    def _process_onboard(self, envs: Iterable[Envelope]) -> list[Envelope]:
        """Apply onboard envelopes to the plant, run the ground segment, record; returns all envelopes."""
        out: list[Envelope] = []
        for e in envs:
            self.plant.on_envelope(e)
            out.append(e)
            g = self.ground.process(e)
            out += g
            for x in g:
                p = x.payload
                if (self.ground_l0_feedback and isinstance(p, Event) and p.code.startswith("PLAUS_")
                        and p.level == "L0"):
                    self._feedback.append(x)
        for e in out:
            self._note(e)
        return out

    def _note(self, e: Envelope) -> None:
        if self.recorder is not None:
            self.recorder.write(e)
        p = e.payload
        if isinstance(p, Event):
            self.events.append(e)
            if p.code.startswith(("ANOM_", "PLAUS_")):
                self.detections.append(e)
        elif isinstance(p, (ModeChange, IncidentNotice)):
            self.events.append(e)

    def step(self) -> list[Envelope]:
        """Advance one 100 ms physics step; returns every envelope produced, in stream order."""
        if self.finished:
            return []
        t = self.step_idx * STEP_US
        self.t_us = t
        onboard: list[Envelope] = []
        sup = self.supervisor
        if self._boot:
            self._boot = False
            onboard += sup.tick(t)
            for g, w in sorted(sup.limits.nominal_w.items()):
                onboard += sup.command_load(g, w, t, authorised=True)[1]
        if self.heartbeat and t % 1_000_000 == 0:
            hb = Envelope(HEARTBEAT_SOURCE, SourceKind.GROUND, self._hb_seq, t, Housekeeping({"ground_heartbeat": 1.0}))
            self._hb_seq += 1
            onboard.append(hb)
            onboard += sup.process(hb)
        fb, self._feedback = self._feedback, []
        for e in fb:
            onboard += sup.process(e)
        while self._timed and self._timed[0][0] <= t:
            _, _, action, args = self._timed.pop(0)
            onboard += self._run_action(action, args, t)
        pend, self._pending = self._pending, []
        for action, args in pend:
            onboard += self._run_action(action, args, t)
        onboard += sup.tick(t)
        onboard += self.tc.tick(t)
        for e in onboard:
            self.plant.on_envelope(e)
        sensors = self.plant.step(t)
        onboard += sensors
        # all readings of this step were sampled before the supervisor reacts to any of them
        for s in sensors:
            if s.source_id != TRUTH_SOURCE:
                resp = sup.process(s)
                for r in resp:
                    self.plant.on_envelope(r)
                onboard += resp
        out: list[Envelope] = []
        for e in onboard:
            out.append(e)
            g = self.ground.process(e)
            out += g
            for x in g:
                p = x.payload
                if (self.ground_l0_feedback and isinstance(p, Event) and p.code.startswith("PLAUS_")
                        and p.level == "L0"):
                    self._feedback.append(x)
        for e in out:
            self._note(e)
        self.step_idx += 1
        end = self.end_us
        if end is not None and t >= end:
            out += self.finish()
        return out

    def run_until(self, t_us: int) -> list[Envelope]:
        """Step until message time reaches ``t_us`` (inclusive); returns everything produced."""
        out: list[Envelope] = []
        while not self.finished and self.step_idx * STEP_US <= t_us:
            out += self.step()
        return out

    def run(self) -> None:
        """Run the scenario to its end (open-ended runs need :meth:`run_until`)."""
        end = self.end_us
        if end is None:
            raise ValueError("open-ended run: use run_until()")
        while not self.finished:
            self.step()

    def finish(self) -> list[Envelope]:
        """Close open incidents, build final reports and close the recording."""
        if self.finished:
            return []
        self.finished = True
        out = self.ground.flush(self.t_us)
        for e in out:
            self._note(e)
        if self.recorder is not None:
            self.recorder.close()
        return out

    # ------------------------------------------------------------------ queries
    def forecast(self, horizon_s: float) -> dict[str, dict[str, float]]:
        """``GET /api/forecast`` body from the twin's current state and commanded loads."""
        fc = self.ground.twin.forecast(float(horizon_s))
        return {n: {"mean": m, "lo": lo, "hi": hi} for n, (m, lo, hi) in fc.items()}

    def truth_limit_crossings(self) -> list[tuple[int, str, float]]:
        """(t_us, node, temp) of every truth limit crossing so far."""
        return list(self.plant.limit_crossings)
