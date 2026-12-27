"""Emulator of the Stage 2 thermal node: what the ESP32 firmware says and hears, over MQTT.

Run it with ``python -m zvezda.virtual_rig``; see ``docs/hil.md``.
"""
from .model import DeviceClock, RigModel, load_config
from .node import VirtualRig

__all__ = ["DeviceClock", "RigModel", "VirtualRig", "load_config"]
