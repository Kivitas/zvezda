"""Ground segment for hardware-in-the-loop: lab twin, anomaly, correlator, autopsy, and ground TC.

The onboard supervisor runs on the node, so the ground never runs one. :class:`SupervisorMirror`
follows what the node reports (mode, loads, arm switch) for the ground-side arm/execute and
interlock checks of :class:`GroundTcService`; the node checks everything again.
"""
from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import replace
from pathlib import Path
from typing import Any

from zvezda.anomaly import (
    DEFAULT_PLAUSIBILITY,
    SHORT_WARMUP_PRESET,
    AnomalyStage,
    IncidentCorrelator,
)
from zvezda.fdir.config import FDIR_CONFIG_DIR, LoadPolicy, SpacecraftLimits, load_yaml
from zvezda.fdir.modes import Emitter
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    LoadCommand,
    Mode,
    ModeChange,
    PowerReading,
    Severity,
    SourceKind,
    TcReport,
    ThermalReading,
)
from zvezda.pipeline import (
    CORRELATOR_ATTACH_PREFIXES,
    CORRELATOR_IGNORE_PREFIXES,
    TWIN_OVERRIDES,
    AutopsyService,
    GroundSegment,
    residual_config,
    subsystem_edges,
    subsystem_map,
    warmup_seconds,
)
from zvezda.sim.plant import REPO_ROOT
from zvezda.tc import TcService
from zvezda.tc.service import Telecommand
from zvezda.twin import TwinStage

from . import wire

LAB_YAML = REPO_ROOT / "config" / "thermal" / "lab_rig.yaml"
#: Consecutive non-finite samples (failed probe CRC) of one source before the ground reports them.
NONFINITE_PERSIST = 3
ACK_TIMEOUT_US = 5_000_000


class HilGround(GroundSegment):
    """:class:`~zvezda.pipeline.GroundSegment` for the lab rig.

    Differences from SIM: lab thermal config, primary probes ``hw.probe.<node>``, detectors use
    the short warm-up preset by default (no orbit period on the bench), the twin initialises each
    node from its first reading whenever that arrives, no stuck check on power channels (an idle
    INA226 may read exactly 0), and one lost sample per source is tolerated.
    """

    def __init__(self, config: str | Path = LAB_YAML, *,
                 anomaly_preset: Mapping[str, Any] | None = SHORT_WARMUP_PRESET,
                 meta: Mapping[str, Any] | None = None) -> None:
        kw = dict(TWIN_OVERRIDES)
        kw.update(primary_source=wire.PROBE_SOURCE_FMT, load_sources=(wire.SUPERVISOR_SOURCE,),
                  init_window_s=1e9)
        self.twin = TwinStage.from_yaml(config, **kw)
        net, power = self.twin.net, self.twin.power
        smap = subsystem_map(net, power)
        smap.update({wire.PROBE_SOURCE_FMT.format(node=n.id): n.subsystem for n in net.nodes})
        smap.update({wire.POWER_SOURCE_FMT.format(group=g): "power" for g in power.groups})
        plaus: dict[str, Any] = {f"thermal.{n.id}": DEFAULT_PLAUSIBILITY["thermal"] for n in net.nodes}
        for g in power.groups:
            plaus[f"power.{g}"] = replace(DEFAULT_PLAUSIBILITY["power"], stuck_window_s=None)
        cfg = residual_config(net, power, anomaly_preset)
        self.anomaly = AnomalyStage(residual_config=cfg, plausibility_config=plaus, subsystem_map=smap,
                                    primary_source=wire.PROBE_SOURCE_FMT)
        self.correlator = IncidentCorrelator(window_s=300.0, edges=subsystem_edges(net, power),
                                             ignore_prefixes=CORRELATOR_IGNORE_PREFIXES,
                                             attach_prefixes=CORRELATOR_ATTACH_PREFIXES, channel_subsystems=smap)
        self.autopsy = AutopsyService(config, meta=meta)
        self.warmup_s = max(warmup_seconds(self.anomaly.config_for(ch)) for ch in cfg)
        self.nonfinite = 0
        # mode caps as the node applies them (non-switchable groups are never capped)
        self.policy = LoadPolicy.from_yaml(fixed=SpacecraftLimits.from_yaml(config).fixed_groups)
        self._bad_run: dict[tuple[str, str], int] = {}
        self._tolerate_loss()

    def _tolerate_loss(self) -> None:
        self.anomaly._seqgap.max_gap = 1

    def reset(self) -> None:
        super().reset()
        self._bad_run.clear()
        self.nonfinite = 0
        self._tolerate_loss()

    def process(self, env: Envelope) -> list[Envelope]:
        p = env.payload
        if isinstance(p, (ThermalReading, PowerReading)):
            value = p.temp_c if isinstance(p, ThermalReading) else p.power_w
            key = (env.source_id, p.node if isinstance(p, ThermalReading) else p.channel)
            if not math.isfinite(value):
                # never feed NaN to the twin; only a persistent failure is an anomaly
                self.nonfinite += 1
                self._bad_run[key] = self._bad_run.get(key, 0) + 1
                if self._bad_run[key] < NONFINITE_PERSIST:
                    return []
                events = self.anomaly.process(env)
                out = list(events)
                for x in events:
                    out += self.correlator.process(x)
                for x in list(out):
                    out += self.autopsy.process(x)
                return out
            self._bad_run.pop(key, None)
        out = super().process(env)
        if isinstance(p, Housekeeping):
            out += self._catch_up_loads(env, p)
        return out

    def _catch_up_loads(self, env: Envelope, p: Housekeeping) -> list[Envelope]:
        """Correct the twin's loads from housekeeping when a ``LoadCommand`` was missed or never seen.

        ``heater_w`` is the heater power the node really drives; the other loads cannot exceed the
        cap of the reported mode (a ground that connects to a node already in SAFE).
        """
        wanted: dict[str, float] = {}
        mode = wire.mode_from_code(p.params["mode"]) if "mode" in p.params else None
        if mode is not None:
            for group, w in self.twin.loads.items():
                wanted[group] = min(w, self.policy.cap_w(mode, group))
        heater = p.params.get(wire.HEATER_KEY)
        if heater is not None and math.isfinite(heater):
            wanted[wire.HEATER_GROUP] = float(heater)
        out: list[Envelope] = []
        for group, value in sorted(wanted.items()):
            if group in self.twin.power.groups and abs(self.twin.loads.get(group, 0.0) - value) > 1e-6:
                cmd = replace(env, source_id=wire.SUPERVISOR_SOURCE, payload=LoadCommand(group, float(value)))
                out += self.twin.process(cmd)
                self.autopsy.process(cmd)
        return out


# ===================================================================== telecommands
class SupervisorMirror:
    """What the ground knows about the node's supervisor; duck-typed for :class:`TcService`."""

    kind = SourceKind.GROUND

    def __init__(self, send: Callable[[int, Any], bool], config: str | Path = LAB_YAML) -> None:
        """``send(tc_id, payload)`` publishes a TC packet to the node."""
        self.send = send
        self.limits = SpacecraftLimits.from_yaml(config)
        self.policy = LoadPolicy.from_yaml(fixed=self.limits.fixed_groups)
        self.rules = load_yaml(FDIR_CONFIG_DIR / "supervisor.yaml")
        self.mode = Mode.BOOT
        self.commanded = dict(self.limits.nominal_w)
        self.faulted_groups: set[str] = set()
        self.arm_switch = False
        self.link_ok = False
        self._temps: dict[str, tuple[int, float]] = {}
        self._t_us = 0

    def observe(self, env: Envelope) -> None:
        """Follow one envelope from the node."""
        p = env.payload
        if env.kind is not SourceKind.HW:
            return
        if isinstance(p, ModeChange):
            self.mode = p.to_mode
            if p.to_mode is Mode.NOMINAL:
                self.faulted_groups.clear()
        elif isinstance(p, LoadCommand) and env.source_id == wire.SUPERVISOR_SOURCE:
            if p.group in self.commanded:
                self.commanded[p.group] = p.power_w
        elif isinstance(p, ThermalReading) and math.isfinite(p.temp_c):
            self._temps[p.node] = (env.t_aligned_us, p.temp_c)
        elif isinstance(p, Event) and p.code == "FDIR_OVERCURRENT":
            self.faulted_groups.add(p.channel.removeprefix("power."))
        elif isinstance(p, Housekeeping):
            h = p.params
            if "arm_switch" in h:
                self.arm_switch = h["arm_switch"] >= 0.5
            mode = wire.mode_from_code(h["mode"]) if "mode" in h else None
            if mode is not None:
                self.mode = mode
            for g, w in self.commanded.items():
                self.commanded[g] = min(w, self.policy.cap_w(self.mode, g))
            if wire.HEATER_KEY in h and wire.HEATER_GROUP in self.commanded:
                self.commanded[wire.HEATER_GROUP] = h[wire.HEATER_KEY]

    # ---- the Supervisor surface TcService uses
    def tick(self, t_us: int) -> list[Envelope]:
        self._t_us = max(self._t_us, t_us)
        return []

    def hot_nodes(self) -> list[str]:
        return sorted(n for n, (t, v) in self._temps.items()
                      if n in self.limits.limit_c and self._t_us - t < 10_000_000 and v >= self.limits.limit_c[n])

    def recover_blockers(self) -> list[str]:
        return [f"thermal.{n}" for n in self.hot_nodes()]

    def load_interlock(self, group: str, power_w: float, authorised: bool = True) -> str:
        if power_w <= self.commanded.get(group, 0.0):
            return ""
        hot = set(self.limits.group_nodes.get(group, ())) & set(self.hot_nodes())
        return f"red limit on {', '.join(sorted(hot))}" if hot else ""


class GroundTcService(TcService):
    """:class:`TcService` whose execution is "send to the node and wait for ``tc_ack``".

    ``submit`` returns reports up to STARTED; the node's ACCEPTED / COMPLETED / FAILED reports
    arrive as telemetry. A command without a final report within 5 s gets a ground FAILED.
    """

    def __init__(self, mirror: SupervisorMirror, *, emulated: bool = False) -> None:
        """``emulated``: the node is the virtual rig, which understands the fault hooks."""
        self.mirror = mirror
        self.emulated = emulated
        super().__init__(mirror, hardware_mode=True)  # type: ignore[arg-type]

    def reset(self) -> None:
        super().reset()
        self._emit = Emitter(wire.TC_SOURCE, SourceKind.GROUND)
        self.pending: dict[int, int] = {}

    def submit(self, command: str, args: Mapping[str, Any] | None, t_us: int,
               step: str = "execute") -> tuple[int, list[Envelope]]:
        self.arm_switch_on = self.mirror.arm_switch and self.mirror.link_ok
        return super().submit(command, args, t_us, step)

    def _interlock(self, cmd: Telecommand) -> str:
        if not self.mirror.link_ok:
            return "no link to the node"
        if cmd.name != "MODE_RECOVER" and self.mirror.mode is Mode.SURVIVAL:
            return "only MODE_RECOVER is accepted in SURVIVAL"
        if cmd.name.startswith("FAULT_"):
            if not self.emulated:
                return "real hardware has no software fault injection"
            if cmd.args["fault"] == "arm_switch":
                return ""      # the emulated switch itself: must work while it is off
        return super()._interlock(cmd)

    def _run(self, cmd: Telecommand, tc_id: int, t_us: int) -> list[Envelope]:
        out = [self._report(t_us, tc_id, "STARTED", f"{cmd.name} sent, awaiting node acknowledgement")]
        load = self._load_request(cmd)
        event = None
        if load:
            payload: Any = LoadCommand(*load)
        elif cmd.name == "MODE_RECOVER":
            payload = Housekeeping({wire.RECOVER_KEY: 1.0})
        elif cmd.name == "FAULT_INJECT":
            a = cmd.args
            payload = Housekeeping({f"{wire.FAULT_INJECT_PREFIX}{a['fault']}.{a['target']}": float(a["magnitude"])})
            event = ("FAULT_INJECTED", dict(a, tc_id=tc_id))
        else:
            payload = Housekeeping({f"{wire.FAULT_CLEAR_PREFIX}{cmd.args['fault']}": 1.0})
            event = ("FAULT_CLEARED", dict(cmd.args, tc_id=tc_id))
        if not self.mirror.send(tc_id, payload):
            return out + [self._report(t_us, tc_id, "FAILED", "could not publish to the node")]
        if event:
            out.append(self._emit(t_us, Event(event[0], Severity.INFO, "fdir", "",
                                              f"{cmd.name} {cmd.args['fault']}", "", event[1])))
        self.pending[tc_id] = t_us
        return out

    def on_node_report(self, report: TcReport) -> None:
        if report.stage in ("COMPLETED", "FAILED", "REJECTED"):
            self.pending.pop(report.tc_id, None)

    def tick(self, t_us: int) -> list[Envelope]:
        out = super().tick(t_us)
        for tc_id, sent in list(self.pending.items()):
            if t_us - sent > ACK_TIMEOUT_US:
                del self.pending[tc_id]
                out.append(self._report(t_us, tc_id, "FAILED", "no acknowledgement from the node"))
        return out
