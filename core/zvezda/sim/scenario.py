"""Scenario files (``scenarios/*.yaml``) and their loader.

A scenario is a timed list of actions applied to a SIM run. Times ``t_s`` are relative to
the end of the pre-roll (the nominal warm-up that arms the anomaly detectors), so a fault
at ``t_s: 0`` is injected the moment the run goes live. Schema::

    id: parasitic_load                 # defaults to the file stem
    name: Parasitic load on 5 V
    description: ...
    duration_s: 900                    # live time after the pre-roll
    seed: 1                            # default seed (API / CLI may override)
    events:
      - {t_s: 120, action: inject, fault: parasitic_load, target: bus_5v, magnitude: 0.4, duration_s: 300}
      - {t_s: 400, action: clear, fault: parasitic_load}
      - {t_s: 500, action: set_load, group: payload, power_w: 1.0}
      - {t_s: 600, action: tc, command: MODE_RECOVER, args: {}}
    ground_truth:                      # what was really wrong (SIM/challenge only)
      - {fault: parasitic_load, target: bus_5v, magnitude: 0.4, unit: W, t_s: 120}

Faults go through the telecommand service (``FAULT_INJECT``), loads through ``SET_LOAD``,
so the onboard supervisor stays the only authority over what the plant does.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from .plant import FAULT_NAMES, REPO_ROOT

SCENARIO_DIR = REPO_ROOT / "scenarios"
ACTIONS = ("inject", "clear", "set_load", "tc")
SCENARIO_KINDS = ("thermal", "fusion")


@dataclass(frozen=True)
class ScenarioEvent:
    """One timed scenario action."""
    t_s: float
    action: str
    args: dict[str, Any] = field(default_factory=dict)


@dataclass(frozen=True)
class Scenario:
    """A loaded scenario (see module docstring)."""
    id: str
    name: str
    description: str
    duration_s: float
    events: tuple[ScenarioEvent, ...] = ()
    ground_truth: tuple[dict[str, Any], ...] = ()
    seed: int = 1
    path: str = ""
    kind: str = "thermal"

    def summary(self) -> dict[str, Any]:
        """``GET /api/scenarios`` entry."""
        return {"id": self.id, "name": self.name, "description": self.description, "duration_s": self.duration_s}

    @staticmethod
    def from_dict(d: dict[str, Any], default_id: str = "", path: str = "") -> Scenario:
        """Validate and build from a parsed YAML mapping."""
        sid = str(d.get("id") or default_id)
        if not sid:
            raise ValueError("scenario needs an id")
        events = []
        for i, e in enumerate(d.get("events") or []):
            e = dict(e)
            try:
                t = float(e.pop("t_s"))
                action = str(e.pop("action"))
            except KeyError as exc:
                raise ValueError(f"{sid}: event {i} needs t_s and action") from exc
            if action not in ACTIONS:
                raise ValueError(f"{sid}: event {i}: unknown action {action!r} (one of {ACTIONS})")
            if t < 0:
                raise ValueError(f"{sid}: event {i}: t_s must be >= 0")
            if action in ("inject", "clear") and e.get("fault") not in FAULT_NAMES + ("all",):
                raise ValueError(f"{sid}: event {i}: unknown fault {e.get('fault')!r}")
            if action == "inject":
                e.setdefault("target", "")
                e["magnitude"] = float(e.get("magnitude", 0.0))
            if action == "set_load" and ("group" not in e or "power_w" not in e):
                raise ValueError(f"{sid}: event {i}: set_load needs group and power_w")
            if action == "tc" and "command" not in e:
                raise ValueError(f"{sid}: event {i}: tc needs command")
            events.append(ScenarioEvent(t, action, e))
        events.sort(key=lambda ev: ev.t_s)
        kind = str(d.get("kind", "thermal"))
        if kind not in SCENARIO_KINDS:
            raise ValueError(f"{sid}: unknown kind {kind!r} (one of {SCENARIO_KINDS})")
        if kind == "fusion" and events:
            raise ValueError(f"{sid}: perception-only fusion scenarios cannot define thermal Plant events")
        duration = float(d.get("duration_s", 600.0))
        if duration <= 0:
            raise ValueError(f"{sid}: duration_s must be > 0")
        return Scenario(id=sid, name=str(d.get("name", sid)), description=str(d.get("description", "")).strip(),
                        duration_s=duration, events=tuple(events),
                        ground_truth=tuple(dict(g) for g in d.get("ground_truth") or []),
                        seed=int(d.get("seed", 1)), path=path, kind=kind)


def load_scenario(ref: str | Path, directory: str | Path = SCENARIO_DIR) -> Scenario:
    """Load by id (``scenarios/<id>.yaml``) or by path."""
    p = Path(ref)
    if p.suffix not in (".yaml", ".yml"):
        p = Path(directory) / f"{ref}.yaml"
    if not p.is_file():
        raise KeyError(f"unknown scenario {ref!r}")
    with open(p, encoding="utf-8") as f:
        d = yaml.safe_load(f) or {}
    return Scenario.from_dict(d, default_id=p.stem, path=str(p))


def list_scenarios(directory: str | Path = SCENARIO_DIR, *, kind: str | None = "thermal") -> list[Scenario]:
    """Scenarios in a directory (thermal by default; pass ``kind=None`` for all), ``nominal`` first."""
    out = [load_scenario(p, directory) for p in sorted(Path(directory).glob("*.yaml"))]
    if kind is not None:
        out = [s for s in out if s.kind == kind]
    return sorted(out, key=lambda s: (s.id != "nominal", s.id))
