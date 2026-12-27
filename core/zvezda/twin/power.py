"""Power model: load groups -> heat per thermal node.

* Each load group dissipates its power into one or more nodes (fractions).
* Groups on a regulated rail draw ``P / efficiency`` from the battery; the loss
  ``P * (1/eta - 1)`` heats the ``regulator`` node.
* The battery supplies everything: ``I = P_batt / V`` and ``I^2 * R_int`` heats the ``battery`` node.

YAML (``power:`` section of a thermal config)::

    power:
      regulator: {node: regulator, efficiency: 0.85}
      battery: {node: battery, voltage_v: 7.4, r_int_ohm: 0.12}
      groups:
        bus_5v: {nominal_w: 2.0, regulated: true, nodes: {fpga: 0.6, radio: 0.4}}
        heater_1: {nominal_w: 0.0, regulated: false, nodes: [battery]}
"""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import yaml

from .network import _group_node_fractions


@dataclass(frozen=True)
class LoadGroup:
    """A commandable load group. ``nodes`` maps node id -> fraction of the group's heat."""
    id: str
    nominal_w: float
    nodes: dict[str, float]
    regulated: bool = True


class PowerModel:
    """Load groups, regulator loss and battery I^2R heating."""

    def __init__(self, groups: Mapping[str, LoadGroup], regulator_node: str = "regulator",
                 regulator_efficiency: float = 0.85, battery_node: str = "battery",
                 battery_voltage_v: float = 7.4, battery_r_int_ohm: float = 0.12) -> None:
        if not 0.0 < regulator_efficiency <= 1.0:
            raise ValueError("regulator efficiency must be in (0, 1]")
        self.groups: dict[str, LoadGroup] = dict(groups)
        self.regulator_node = regulator_node
        self.regulator_efficiency = float(regulator_efficiency)
        self.battery_node = battery_node
        self.battery_voltage_v = float(battery_voltage_v)
        self.battery_r_int_ohm = float(battery_r_int_ohm)

    @classmethod
    def from_yaml(cls, path: str | Path) -> PowerModel:
        """Load the ``power:`` section of a thermal config file."""
        with open(path, encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        return cls.from_dict(cfg)

    @classmethod
    def from_dict(cls, cfg: Mapping[str, Any]) -> PowerModel:
        """Build from a parsed config (whole file, or just its ``power:`` mapping)."""
        p = cfg.get("power", cfg)
        groups = {}
        for gid, g in (p.get("groups") or {}).items():
            groups[str(gid)] = LoadGroup(id=str(gid), nominal_w=float(g.get("nominal_w", 0.0)),
                                         nodes=_group_node_fractions(g), regulated=bool(g.get("regulated", True)))
        reg = p.get("regulator") or {}
        bat = p.get("battery") or {}
        return cls(groups, regulator_node=str(reg.get("node", "regulator")),
                   regulator_efficiency=float(reg.get("efficiency", 0.85)),
                   battery_node=str(bat.get("node", "battery")),
                   battery_voltage_v=float(bat.get("voltage_v", 7.4)),
                   battery_r_int_ohm=float(bat.get("r_int_ohm", 0.12)))

    def nominal_loads(self) -> dict[str, float]:
        """Nominal power per group (W) from the config."""
        return {gid: g.nominal_w for gid, g in self.groups.items()}

    def group_power_w(self, load_cmds: Mapping[str, float], extra: Mapping[str, float] | None = None
                      ) -> dict[str, float]:
        """Actual power per group = commanded + extra (clipped at 0). Groups missing from load_cmds are 0."""
        extra = extra or {}
        for k in load_cmds:
            if k not in self.groups:
                raise KeyError(f"unknown load group {k!r}")
        return {gid: max(0.0, float(load_cmds.get(gid, 0.0)) + float(extra.get(gid, 0.0)))
                for gid in self.groups}

    def battery_power_w(self, load_cmds: Mapping[str, float], extra: Mapping[str, float] | None = None) -> float:
        """Power drawn from the battery (W), including regulator losses."""
        eta = self.regulator_efficiency
        gp = self.group_power_w(load_cmds, extra)
        return float(sum(p / eta if self.groups[g].regulated else p for g, p in gp.items()))

    def node_heat_w(self, load_cmds: Mapping[str, float], extra: Mapping[str, float] | None = None
                    ) -> dict[str, float]:
        """Heat per node (W) for commanded loads plus ``extra`` (hidden/parasitic loads, SIM truth).

        ``extra`` keys are load-group ids (the extra power flows through that group's rail, so it
        also adds regulator and battery losses), or ``"node:<id>"`` for heat dissipated directly
        in a node (drawn from the battery, unregulated).
        """
        extra = dict(extra or {})
        direct = {k[5:]: float(v) for k, v in extra.items() if k.startswith("node:")}
        grp_extra = {k: v for k, v in extra.items() if not k.startswith("node:")}
        for k in grp_extra:
            if k not in self.groups:
                raise KeyError(f"unknown load group {k!r}")
        gp = self.group_power_w(load_cmds, grp_extra)
        heat: dict[str, float] = {}
        eta = self.regulator_efficiency
        reg_loss = 0.0
        batt_w = 0.0
        for gid, p in gp.items():
            g = self.groups[gid]
            for nid, frac in g.nodes.items():
                heat[nid] = heat.get(nid, 0.0) + p * frac
            if g.regulated:
                reg_loss += p * (1.0 / eta - 1.0)
                batt_w += p / eta
            else:
                batt_w += p
        for nid, w in direct.items():
            heat[nid] = heat.get(nid, 0.0) + max(0.0, w)
            batt_w += max(0.0, w)
        if reg_loss:
            heat[self.regulator_node] = heat.get(self.regulator_node, 0.0) + reg_loss
        i = batt_w / self.battery_voltage_v
        if i:
            heat[self.battery_node] = heat.get(self.battery_node, 0.0) + i * i * self.battery_r_int_ohm
        return heat
