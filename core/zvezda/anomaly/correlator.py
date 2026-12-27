"""IncidentCorrelator: merge events close in time and connected in the subsystem graph.

Rules
-----
* An incoming ``Event`` joins an **open** incident if its time is within
  ``window_s`` of the incident's last event **and** its subsystem equals, or is
  adjacent in the subsystem graph to, a subsystem already in the incident.
  If several open incidents qualify, it joins the oldest (lowest id); incidents
  are never merged with each other (keeps ids and history stable).
* Otherwise it opens a new incident (``INCIDENT_OPEN``); joining emits
  ``INCIDENT_UPDATE``.
* An incident closes (``INCIDENT_CLOSE``) once message time passes
  ``last_t_us + window_s``. Time advances on **every** envelope given to
  :meth:`process` (feed it the whole stream, not only events), or call
  :meth:`flush` at end of run.
* Ignored codes: every code starting with an ``ignore_prefixes`` entry (default
  ``INCIDENT_`` = our own output and ``FAULT_`` = fault-injection markers such as
  ``FAULT_INJECTED`` / ``FAULT_CLEARED``: ground truth must never leak into incidents /
  autopsy), plus any exact code in ``ignore_codes``.
* **Attach-only** codes (``attach_prefixes``, default ``FDIR_``): onboard FDIR reactions
  (limit, overcurrent, isolation, load shed ...) are consequences, not detections. They
  never open an incident; they join the open incident they belong to and do not extend
  its time window. They carry subsystem ``"fdir"``, so they are matched by **channel**
  instead: an incident that already has the same channel (``@source`` suffixes ignored,
  e.g. FDIR ``thermal.fpga@sim.probe.fpga`` matches ``thermal.fpga``) wins; otherwise the
  oldest open incident connected to the channel's subsystem (``channel_subsystems`` map,
  default: the channel prefix). An FDIR event that matches nothing (e.g.
  ``host.heartbeat``) stays context only (the autopsy still sees it).

Incident event data::

    incident_id   "INC-0001", ... (deterministic, in order of opening)
    event_ids     ["<source_id>:<seq>", ...]   member events, arrival order
    event_codes   [code, ...]                  parallel to event_ids
    event_channels[channel, ...]               parallel to event_ids
    channels      unique channels, first-seen order (channels[0] fired first)
    subsystems    unique subsystems, first-seen order
    first_channel, first_code                  source tagging (plan section 7, rule 6)
    first_t_us    detection time of the first member event (t_aligned_us)
    last_t_us     detection time of the latest member event
    onset_t_us    earliest estimated onset (min of member data["first_t_us"])
    n_events

Envelope time of OPEN/UPDATE is the triggering event's time; of CLOSE the time
of the envelope that revealed the timeout (data ``t_close_us`` = last_t_us + window).
"""
from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from typing import Any

from zvezda.messages import Envelope, Event, Severity, SourceKind, Stage

from ..twin.channels import base_channel

SOURCE_ID = "ground.incident"

DEFAULT_GRAPH_EDGES: tuple[tuple[str, str], ...] = (
    ("power", "thermal"),
    ("thermal", "structure"),
    ("sonar", "fusion"),
)

DEFAULT_IGNORE_CODES: tuple[str, ...] = ()
DEFAULT_IGNORE_PREFIXES: tuple[str, ...] = ("INCIDENT_", "FAULT_")
DEFAULT_ATTACH_PREFIXES: tuple[str, ...] = ("FDIR_",)

_SEV_ORDER = [Severity.INFO, Severity.LOW, Severity.MEDIUM, Severity.HIGH, Severity.CRITICAL]


@dataclass
class _Incident:
    incident_id: str
    subsystem: str
    first_t_us: int
    last_t_us: int
    onset_t_us: int
    severity: Severity
    event_ids: list[str] = field(default_factory=list)
    event_codes: list[str] = field(default_factory=list)
    event_channels: list[str] = field(default_factory=list)
    channels: list[str] = field(default_factory=list)
    subsystems: list[str] = field(default_factory=list)

    def add(self, env: Envelope, ev: Event, extend: bool = True) -> None:
        self.event_ids.append(f"{env.source_id}:{env.seq}")
        self.event_codes.append(ev.code)
        self.event_channels.append(ev.channel)
        if ev.channel not in self.channels:
            self.channels.append(ev.channel)
        if ev.subsystem not in self.subsystems:
            self.subsystems.append(ev.subsystem)
        if _SEV_ORDER.index(ev.severity) > _SEV_ORDER.index(self.severity):
            self.severity = ev.severity
        if not extend:
            return
        self.last_t_us = max(self.last_t_us, env.t_aligned_us)
        onset = ev.data.get("first_t_us", env.t_aligned_us) if isinstance(ev.data, dict) else env.t_aligned_us
        self.onset_t_us = min(self.onset_t_us, int(onset))

    def data(self) -> dict[str, Any]:
        return {
            "incident_id": self.incident_id,
            "event_ids": list(self.event_ids),
            "event_codes": list(self.event_codes),
            "event_channels": list(self.event_channels),
            "channels": list(self.channels),
            "subsystems": list(self.subsystems),
            "first_channel": self.event_channels[0] if self.event_channels else "",
            "first_code": self.event_codes[0] if self.event_codes else "",
            "first_t_us": self.first_t_us,
            "last_t_us": self.last_t_us,
            "onset_t_us": self.onset_t_us,
            "n_events": len(self.event_ids),
        }


class IncidentCorrelator(Stage):
    """Groups Event envelopes into incidents.

    Args:
        window_s: max gap between an incident's last event and a new member.
        edges: undirected subsystem adjacency (same subsystem is always connected).
        ignore_codes: exact event codes never grouped.
        ignore_prefixes: code prefixes never grouped (``INCIDENT_`` is always ignored).
        attach_prefixes: code prefixes that only join an open incident (see module docstring).
        channel_subsystems: ``{channel: subsystem}`` used to place attach-only events.
        source_id: source id of emitted incident events.
    """

    def __init__(self, window_s: float = 120.0, edges: Iterable[tuple[str, str]] = DEFAULT_GRAPH_EDGES,
                 ignore_codes: Iterable[str] = DEFAULT_IGNORE_CODES,
                 ignore_prefixes: Iterable[str] = DEFAULT_IGNORE_PREFIXES,
                 attach_prefixes: Iterable[str] = DEFAULT_ATTACH_PREFIXES,
                 channel_subsystems: Mapping[str, str] | None = None, source_id: str = SOURCE_ID) -> None:
        self.window_us = round(window_s * 1e6)
        self.adj: dict[str, set[str]] = {}
        for a, b in edges:
            self.adj.setdefault(a, set()).add(b)
            self.adj.setdefault(b, set()).add(a)
        self.ignore_codes = set(ignore_codes)
        self.ignore_prefixes = tuple(dict.fromkeys(("INCIDENT_", *ignore_prefixes)))
        self.attach_prefixes = tuple(attach_prefixes)
        self.channel_subsystems = dict(channel_subsystems or {})
        self.source_id = source_id
        self.reset()

    def reset(self) -> None:
        """Close nothing, forget everything, restart ids at INC-0001."""
        self._seq = 0
        self._next_id = 1
        self._open: list[_Incident] = []
        self.closed: list[dict[str, Any]] = []

    def connected(self, a: str, b: str) -> bool:
        """True if subsystems ``a`` and ``b`` are the same or adjacent."""
        return a == b or b in self.adj.get(a, ())

    def _emit(self, t_us: int, code: str, inc: _Incident, extra: dict[str, Any] | None = None) -> Envelope:
        self._seq += 1
        data = inc.data()
        if extra:
            data.update(extra)
        first_ch = data["first_channel"]
        msg = (f"{code[9:]} {inc.incident_id}: {data['n_events']} event(s) on "
               f"{', '.join(inc.channels)} (first: {first_ch})")
        return Envelope(source_id=self.source_id, kind=SourceKind.GROUND, seq=self._seq, t_aligned_us=t_us,
                        payload=Event(code=code, severity=inc.severity, subsystem=inc.subsystem,
                                      channel=first_ch, message=msg, data=data))

    def _close_expired(self, t_us: int, force: bool = False) -> list[Envelope]:
        out: list[Envelope] = []
        keep: list[_Incident] = []
        for inc in self._open:
            if force or t_us - inc.last_t_us > self.window_us:
                env = self._emit(t_us, "INCIDENT_CLOSE", inc, {"t_close_us": inc.last_t_us + self.window_us})
                self.closed.append(env.payload.data)  # type: ignore[union-attr]
                out.append(env)
            else:
                keep.append(inc)
        self._open = keep
        return out

    def process(self, env: Envelope) -> list[Envelope]:
        """Advance time with any envelope; group Event envelopes."""
        t = env.t_aligned_us
        out = self._close_expired(t)
        ev = env.payload
        if not isinstance(ev, Event) or ev.code.startswith(self.ignore_prefixes) or ev.code in self.ignore_codes:
            return out
        if self.attach_prefixes and ev.code.startswith(self.attach_prefixes):
            inc = self._attach_target(ev.channel)
            if inc is not None:
                inc.add(env, ev, extend=False)
                out.append(self._emit(t, "INCIDENT_UPDATE", inc))
            return out
        for inc in self._open:  # oldest first
            if any(self.connected(ev.subsystem, s) for s in inc.subsystems):
                inc.add(env, ev)
                out.append(self._emit(t, "INCIDENT_UPDATE", inc))
                return out
        inc = _Incident(incident_id=f"INC-{self._next_id:04d}", subsystem=ev.subsystem, first_t_us=t,
                        last_t_us=t, onset_t_us=t, severity=ev.severity)
        self._next_id += 1
        inc.add(env, ev)
        self._open.append(inc)
        out.append(self._emit(t, "INCIDENT_OPEN", inc))
        return out

    def _channel_subsystem(self, channel: str) -> str:
        base = base_channel(channel)
        for key in (channel, base):
            if key in self.channel_subsystems:
                return self.channel_subsystems[key]
        return base.split(".", 1)[0] if "." in base else base

    def _attach_target(self, channel: str) -> _Incident | None:
        """Open incident an attach-only event on ``channel`` belongs to (None: context only)."""
        if not channel:
            return None
        base = base_channel(channel)
        for inc in self._open:
            if any(base_channel(c) == base for c in inc.channels):
                return inc
        sub = self._channel_subsystem(channel)
        for inc in self._open:
            if any(self.connected(sub, s) for s in inc.subsystems):
                return inc
        return None

    def flush(self, t_us: int) -> list[Envelope]:
        """Close all open incidents (end of run)."""
        return self._close_expired(t_us, force=True)

    @property
    def open_incidents(self) -> list[str]:
        """Ids of currently open incidents."""
        return [i.incident_id for i in self._open]
