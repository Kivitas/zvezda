"""IncidentReport: the Machine Autopsy output (plan.md §8.1).

Sections are kept strictly apart:

* MEASURED     facts read from telemetry, each with a graph link
* TIMELINE     ordered events with FDIR level
* CORRELATION  things seen together (never phrased as cause)
* HYPOTHESES   ranked explanations, probability, evidence for / against
* GROUND TRUTH only when supplied and ``reveal`` is set
* STATUS       "INVESTIGATION REQUIRED — Root cause: NOT CONFIRMED" unless confirmed
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any

from .ranking import Hypothesis
from .signatures import UNKNOWN

STATUS_OPEN = "INVESTIGATION REQUIRED — Root cause: NOT CONFIRMED"
CONFIRM_THRESHOLD = 0.9

SECTION_MEASURED = "MEASURED (facts; each links to a graph)"
SECTION_TIMELINE = "TIMELINE"
SECTION_CORRELATION = "CORRELATION (seen together; not proof)"
SECTION_HYPOTHESES = "HYPOTHESES (ranked, probability 0–1, evidence for / against)"
SECTION_GROUND_TRUTH = "GROUND TRUTH (SIM/challenge only, revealed after finalising)"
SECTION_STATUS = "STATUS"


def fmt_clock(t_us: int) -> str:
    """HH:MM:SS.mmm of an aligned timestamp."""
    ms_total = round(t_us / 1000)
    sign = "-" if ms_total < 0 else ""
    ms_total = abs(ms_total)
    h, rem = divmod(ms_total, 3_600_000)
    m, rem = divmod(rem, 60_000)
    s, ms = divmod(rem, 1000)
    return f"{sign}{h:02d}:{m:02d}:{s:02d}.{ms:03d}"


def fmt_rel(t_us: int, t0_us: int) -> str:
    """'t0', 't0+12 s', 't0−41 s' (unicode minus, as in plan §8.1)."""
    dt = (t_us - t0_us) / 1e6
    if abs(dt) < 0.05:
        return "t0"
    txt = f"{abs(dt):.1f}".rstrip("0").rstrip(".")
    return f"t0{'+' if dt > 0 else '−'}{txt} s"


@dataclass
class IncidentReport:
    """A finished autopsy report. Use :meth:`to_markdown` / :meth:`to_dict`."""

    incident_id: str
    title: str
    severity: str
    t0_us: int
    mode_from: str
    mode_to: str
    config_hash: str
    git_sha: str
    recording: str
    library_hash: str
    measured: list[dict[str, Any]]
    timeline: list[dict[str, Any]]
    correlation: list[str]
    hypotheses: list[Hypothesis]
    components: list[dict[str, Any]]
    status: str = STATUS_OPEN
    confirmed: bool = False
    ground_truth: str | None = None
    ground_truth_labels: list[str] | None = None
    extra: dict[str, Any] = field(default_factory=dict)

    # ------------------------------------------------------------ queries
    @property
    def ranked(self) -> list[str]:
        """Class labels in rank order (UNKNOWN included)."""
        return [h.fault for h in self.hypotheses]

    @property
    def top(self) -> Hypothesis:
        """Highest-ranked hypothesis."""
        return self.hypotheses[0]

    def prob(self, fault: str) -> float:
        """Posterior of ``fault`` (0 if absent)."""
        return next((h.prob for h in self.hypotheses if h.fault == fault), 0.0)

    # ------------------------------------------------------------ export
    def to_dict(self) -> dict[str, Any]:
        """JSON-serialisable dict (served by ``GET /api/incidents/{id}`` as ``report``)."""
        d: dict[str, Any] = {
            "incident_id": self.incident_id,
            "title": self.title,
            "severity": self.severity,
            "t0_us": int(self.t0_us),
            "t0": fmt_clock(self.t0_us),
            "mode": {"from": self.mode_from, "to": self.mode_to},
            "provenance": {"config_hash": self.config_hash, "git_sha": self.git_sha,
                           "recording": self.recording, "library_hash": self.library_hash},
            "measured": self.measured,
            "timeline": self.timeline,
            "correlation": list(self.correlation),
            "hypotheses": [h.to_dict() for h in self.hypotheses],
            "components": self.components,
            "status": self.status,
            "confirmed": self.confirmed,
        }
        if self.ground_truth is not None:
            d["ground_truth"] = {"text": self.ground_truth, "labels": list(self.ground_truth_labels or [])}
        if self.extra:
            d["extra"] = self.extra
        return json.loads(json.dumps(d, default=_json_default))

    def to_markdown(self) -> str:
        """Human report in the style of plan.md §8.1."""
        mode = self.mode_from if self.mode_from == self.mode_to else f"{self.mode_from} → {self.mode_to}"
        lines = [
            f"# ZVEZDA INCIDENT REPORT #{self.incident_id}",
            "",
            f"`t0 = {fmt_clock(self.t0_us)}` · mode: **{mode}**  ",
            f"**EVENT: {self.title} — Severity: {self.severity}**  ",
            (f"config {_short(self.config_hash)} · git {_short(self.git_sha)} · recording {self.recording or 'n/a'}"
            f" · signatures {_short(self.library_hash)}"),
            "",
            f"## {SECTION_MEASURED}",
        ]
        if self.measured:
            for m in self.measured:
                tag = "   ← first channel to fire" if m.get("first_to_fire") else ""
                ln = m["link"]
                lines.append(f"- {m['text']}{tag}  "
                             f"<sub>[graph {ln['channel']} {fmt_rel(ln['t_from_us'], self.t0_us)} … "
                             f"{fmt_rel(ln['t_to_us'], self.t0_us)}]</sub>")
        else:
            lines.append("- (no measured deviations available)")
        lines += ["", f"## {SECTION_TIMELINE}"]
        for e in self.timeline:
            lvl = f" ({e['level']})" if e.get("level") else ""
            lines.append(f"- `{fmt_rel(e['t_us'], self.t0_us):>9}`  {e['text']}{lvl}")
        lines += ["", f"## {SECTION_CORRELATION}"]
        lines += [f"- {c}" for c in self.correlation] or ["- (nothing noted)"]
        lines += ["", f"## {SECTION_HYPOTHESES}"]
        rank = 0
        unknown = None
        for h in self.hypotheses:
            if h.fault == UNKNOWN:
                unknown = h
                continue
            if rank >= 5 and h.prob < 0.01:
                continue
            rank += 1
            lines.append(f"{rank}. **{h.name}** (`{h.fault}`) — **{h.prob:.2f}**")
            lines.append(f"   - for: {'; '.join(h.evidence_for) or '—'}")
            lines.append(f"   - against: {'; '.join(h.evidence_against) or '—'}")
        if unknown is not None:
            note = "; ".join(unknown.evidence_for + unknown.evidence_against)
            lines.append(f"- **UNKNOWN** (no library fault) — **{unknown.prob:.2f}**" + (f" — {note}" if note else ""))
        if len(self.components) > 1:
            lines.append("")
            lines.append(f"_Alarms split into {len(self.components)} separate groups; probabilities are a "
                         "mixture over groups (possible compound fault)._")
        if self.ground_truth is not None:
            lines += ["", f"## {SECTION_GROUND_TRUTH}", f"- {self.ground_truth}"]
        lines += ["", f"## {SECTION_STATUS}", f"**{self.status}**", ""]
        return "\n".join(lines)


def _short(h: str) -> str:
    return (h or "n/a")[:7]


def _json_default(o: Any) -> Any:
    if hasattr(o, "item"):
        return o.item()
    if hasattr(o, "value"):
        return o.value
    return str(o)
