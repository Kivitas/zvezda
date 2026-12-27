"""Residual / plausibility channel names for thermal sources.

Naming rule (shared by the twin, the anomaly engine, the autopsy and the UI):

* ``thermal.<node>``                 the node's **primary** probe (default source id ``sim.probe.<node>``)
* ``thermal.<node>@<short_source>``  any other source on that node, e.g. ``thermal.battery@ir_array``
  for source ``sim.ir_array`` (``short_source`` = source id without its first dotted segment)
* ``power.<group>``                  power channels (one source per group)

Keeping every source on its own channel matters for the anomaly engine: two sources with
different biases and noise on one channel make the 1 s bin means alternate between them,
which breaks the AR(1) model and multiplies the false-alarm rate.
"""
from __future__ import annotations

#: Default primary source id pattern (SIM plant probes).
PRIMARY_SOURCE_FMT = "sim.probe.{node}"
SOURCE_SEP = "@"


def short_source(source_id: str) -> str:
    """``sim.ir_array`` -> ``ir_array``; ids without a dot are returned unchanged."""
    return source_id.split(".", 1)[1] if "." in source_id else source_id


def is_primary(node: str, source_id: str, primary_fmt: str | None = PRIMARY_SOURCE_FMT) -> bool:
    """True if ``source_id`` is the primary probe of ``node`` (``primary_fmt=None``: every source is)."""
    return primary_fmt is None or source_id == primary_fmt.format(node=node)


def thermal_channel(node: str, source_id: str, primary_fmt: str | None = PRIMARY_SOURCE_FMT) -> str:
    """Channel name of a thermal reading of ``node`` from ``source_id`` (see module docstring)."""
    if is_primary(node, source_id, primary_fmt):
        return f"thermal.{node}"
    return f"thermal.{node}{SOURCE_SEP}{short_source(source_id)}"


def split_channel(channel: str) -> tuple[str, str, str]:
    """``"thermal.battery@ir_array"`` -> ``("thermal", "battery", "ir_array")``; no source -> ``""``."""
    kind, _, rest = channel.partition(".")
    if not rest:
        return channel, "", ""
    name, _, src = rest.partition(SOURCE_SEP)
    return kind, name, src


def base_channel(channel: str) -> str:
    """Channel without its ``@source`` suffix (``thermal.battery@ir_array`` -> ``thermal.battery``)."""
    return channel.split(SOURCE_SEP, 1)[0]
