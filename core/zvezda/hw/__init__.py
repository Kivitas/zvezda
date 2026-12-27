"""Ground-side hardware ingest (Stage 2): time sync, MQTT/serial ingest and the HIL ground pipeline.

Wire conventions are in :mod:`zvezda.hw.wire`; see ``docs/hil.md``.
"""
from .clock import GroundClock
from .ingest import IngestStats, MqttIngest, SerialIngest
from .timesync import TimeSync

__all__ = ["GroundClock", "IngestStats", "MqttIngest", "SerialIngest", "TimeSync"]
