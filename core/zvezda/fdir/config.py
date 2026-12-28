"""Configuration loading for the onboard FDIR logic."""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

from zvezda.messages import Mode

_ROOT = Path(__file__).resolve().parents[3]
FDIR_CONFIG_DIR = _ROOT / "config" / "fdir"
DEFAULT_SPACECRAFT = _ROOT / "config" / "thermal" / "spacecraft.yaml"


def load_yaml(path: str | Path) -> dict[str, Any]:
    """Read a YAML mapping."""
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


@dataclass(frozen=True)
class SpacecraftLimits:
    """The part of the spacecraft config the supervisor needs."""
    limit_c: dict[str, float]          # node id -> red limit
    nominal_w: dict[str, float]        # load group -> nominal power
    group_nodes: dict[str, tuple[str, ...]]  # load group -> heated nodes
    # Groups with ``switchable: false``: the hardware cannot switch or reduce them (the lab
    # rig's bus_5v dummy loads). Mode caps do not apply to them and they are never shed;
    # an overcurrent on one sends the rig to SAFE, like a protected group.
    fixed_groups: frozenset[str] = frozenset()
    critical_c: dict[str, float] = field(default_factory=dict)  # optional per-node critical limit

    @staticmethod
    def from_yaml(path: str | Path = DEFAULT_SPACECRAFT) -> SpacecraftLimits:
        cfg = load_yaml(path)
        groups = cfg["power"]["groups"]
        limit_c = {n["id"]: float(n["limit_c"]) for n in cfg["nodes"] if "limit_c" in n}
        critical_c = {
            n["id"]: float(n["critical_c"])
            for n in cfg["nodes"]
            if "limit_c" in n and "critical_c" in n
        }
        for nid, crit in critical_c.items():
            if not (crit > limit_c[nid]):
                raise ValueError(
                    f"thermal limit for {nid!r}: critical_c ({crit}) <= red_c ({limit_c[nid]})"
                )
        return SpacecraftLimits(
            limit_c=limit_c,
            nominal_w={g: float(v["nominal_w"]) for g, v in groups.items()},
            group_nodes={g: tuple(v["nodes"]) for g, v in groups.items()},
            fixed_groups=frozenset(g for g, v in groups.items() if v.get("switchable", True) is False),
            critical_c=critical_c,
        )


class LoadPolicy:
    """Allowed-load policy per mode. A cap of ``inf`` is unrestricted, ``0`` is shed."""

    def __init__(self, spec: dict[str, dict[str, Any]], fixed: frozenset[str] | set[str] = frozenset()) -> None:
        def watts(v: float | None) -> float:
            return math.inf if v is None else float(v)

        self._default: dict[Mode, float] = {}
        self._caps: dict[Mode, dict[str, float]] = {}
        for mode in Mode:
            entry = spec[mode.value]
            self._default[mode] = watts(entry.get("default"))
            self._caps[mode] = {g: watts(v) for g, v in (entry.get("caps") or {}).items()}
        self._spec = spec
        self.fixed = frozenset(fixed)   # non-switchable groups: never capped

    @staticmethod
    def from_yaml(path: str | Path = FDIR_CONFIG_DIR / "modes.yaml",
                  fixed: frozenset[str] | set[str] = frozenset()) -> LoadPolicy:
        return LoadPolicy(load_yaml(path), fixed)

    def with_fixed(self, fixed: frozenset[str] | set[str]) -> LoadPolicy:
        """The same policy, with ``fixed`` (non-switchable) groups exempt from every cap."""
        return self if frozenset(fixed) == self.fixed else LoadPolicy(self._spec, fixed)

    def cap_w(self, mode: Mode, group: str) -> float:
        """Maximum power allowed for ``group`` in ``mode`` (``inf`` for a non-switchable group)."""
        if group in self.fixed:
            return math.inf
        return self._caps[mode].get(group, self._default[mode])

    def is_shed(self, mode: Mode, group: str) -> bool:
        return self.cap_w(mode, group) <= 0.0
