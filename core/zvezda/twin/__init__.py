"""ZVEZDA thermal / power / orbit digital twin.

Public API (see CONTRACTS.md, "Twin API")::

    net = ThermalNetwork.from_yaml("config/thermal/spacecraft.yaml")
    env = net.environment                      # OrbitEnvironment or LabEnvironment from YAML
    power = PowerModel.from_yaml("config/thermal/spacecraft.yaml")
    x = net.initial_state(T0_c=20.0)
    x = net.step(x, 0.1, power.node_heat_w(power.nominal_loads(), {}), env, t_s=0.0)
    net.temps_c(x); net.forecast(x, 900, heat, env, t_s, ensemble=32)
    stage = TwinStage.from_yaml("config/thermal/spacecraft.yaml")
"""
from .channels import (
    PRIMARY_SOURCE_FMT,
    base_channel,
    is_primary,
    short_source,
    split_channel,
    thermal_channel,
)
from .environment import Boundary, Environment, LabEnvironment, OrbitEnvironment, make_environment
from .network import LinkSpec, NodeSpec, RadLinkSpec, ThermalNetwork, Uncertainty, summarize_ensemble
from .power import LoadGroup, PowerModel
from .stage import TwinStage

__all__ = [
    "PRIMARY_SOURCE_FMT",
    "Boundary",
    "Environment",
    "LabEnvironment",
    "LinkSpec",
    "LoadGroup",
    "NodeSpec",
    "OrbitEnvironment",
    "PowerModel",
    "RadLinkSpec",
    "ThermalNetwork",
    "TwinStage",
    "Uncertainty",
    "base_channel",
    "is_primary",
    "make_environment",
    "short_source",
    "split_channel",
    "summarize_ensemble",
    "thermal_channel",
]
