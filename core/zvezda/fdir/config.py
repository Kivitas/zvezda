"""Configuration loading for the onboard FDIR logic."""
from __future__ import annotations

import math
from dataclasses import dataclass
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

    @staticmethod
    def from_yaml(path: str | Path = DEFAULT_SPACECRAFT) -> SpacecraftLimits:
        cfg = load_yaml(path)
        groups = cfg["power"]["groups"]
        return SpacecraftLimits(
            limit_c={n["id"]: float(n["limit_c"]) for n in cfg["nodes"] if "limit_c" in n},
            nominal_w={g: float(v["nominal_w"]) for g, v in groups.items()},
            group_nodes={g: tuple(v["nodes"]) for g, v in groups.items()},
        )


class LoadPolicy:
    """Allowed-load policy per mode. A cap of ``inf`` is unrestricted, ``0`` is shed."""

    def __init__(self, spec: dict[str, dict[str, Any]]) -> None:
        def watts(v: float | None) -> float:
            return math.inf if v is None else float(v)

        self._default: dict[Mode, float] = {}
        self._caps: dict[Mode, dict[str, float]] = {}
        for mode in Mode:
            entry = spec[mode.value]
            self._default[mode] = watts(entry.get("default"))
            self._caps[mode] = {g: watts(v) for g, v in (entry.get("caps") or {}).items()}

    @staticmethod
    def from_yaml(path: str | Path = FDIR_CONFIG_DIR / "modes.yaml") -> LoadPolicy:
        return LoadPolicy(load_yaml(path))

    def cap_w(self, mode: Mode, group: str) -> float:
        """Maximum power allowed for ``group`` in ``mode``."""
        return self._caps[mode].get(group, self._default[mode])

    def is_shed(self, mode: Mode, group: str) -> bool:
        return self.cap_w(mode, group) <= 0.0
