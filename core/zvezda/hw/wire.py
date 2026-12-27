"""What is on the wire between the ground and a node (CONTRACTS.md "Stage 2"), in one place.

Every MQTT payload is one CCSDS Space Packet holding a protobuf ``Envelope``. Both the ground
ingest and the virtual rig use these helpers.

Conventions fixed here (the contract leaves them open):

* The node publishes the supervisor's ``LoadCommand``, ``Event`` and ``ModeChange`` envelopes on
  ``tm`` with ``source_id = "onboard.supervisor"``. The ground twin needs the ``LoadCommand``.
  Events, mode changes, loads, telecommands and TC reports use QoS 1, periodic data QoS 0.
* Node housekeeping: ``source_id = "hw.<node>"``; ``mode`` is the protobuf ``Mode`` number
  (BOOT=1 .. SURVIVAL=5), ``arm_switch`` 0/1, ``heater_w`` = power actually driven (the ground
  uses it to catch up a missed heater ``LoadCommand``), ``wifi_rssi``, ``heap``, ``uptime_s``,
  ``sync_offset_us`` (node minus ground, informational).
* A telecommand's ``tc_id`` is the ``Envelope.seq`` of the TC packet; the node echoes it in its
  ``TcReport`` on ``tc_ack``.
* Emulator-only fault hooks: ``Housekeeping {"fault_inject.<fault>.<target>": magnitude}`` and
  ``{"fault_clear.<fault>": 1}``. Real firmware ignores unknown keys.
"""
from __future__ import annotations

from zvezda.messages import Envelope, Housekeeping, Mode, Payload, SourceKind

CHANNELS_UP = ("tm", "sync", "tc_ack")

SUPERVISOR_SOURCE = "onboard.supervisor"
NODE_TC_SOURCE = "onboard.tc"
TC_SOURCE = "ground.tc"
HEARTBEAT_SOURCE = "ground.heartbeat"
SYNC_SOURCE = "ground.timesync"
PROBE_SOURCE_FMT = "hw.probe.{node}"
POWER_SOURCE_FMT = "hw.power.{group}"
NODE_SOURCE_FMT = "hw.{node}"

HEARTBEAT_KEY = "ground_heartbeat"
RECOVER_KEY = "mode_recover"
SYNC_REQ_KEY = "time_sync_req"
FAULT_INJECT_PREFIX = "fault_inject."
FAULT_CLEAR_PREFIX = "fault_clear."
HEATER_KEY = "heater_w"
HEATER_GROUP = "heater_1"

_MODE_CODES = {m: i for i, m in enumerate(Mode, start=1)}


def qos(env: Envelope) -> int:
    """1 for what must not be lost (events, modes, loads, reports), 0 for periodic data."""
    return 1 if env.type in ("event", "mode", "load_cmd", "tc_report") else 0


def topic(node: str, channel: str) -> str:
    return f"zvezda/{node}/{channel}"


def mode_code(mode: Mode) -> int:
    return _MODE_CODES[mode]


def mode_from_code(code: float) -> Mode | None:
    return next((m for m, c in _MODE_CODES.items() if c == int(code)), None)


def ground_envelope(source: str, seq: int, t_us: int, payload: Payload) -> Envelope:
    return Envelope(source, SourceKind.GROUND, seq, t_us, payload)


def hk(source: str, seq: int, t_us: int, params: dict[str, float]) -> Envelope:
    return ground_envelope(source, seq, t_us, Housekeeping({k: float(v) for k, v in params.items()}))
