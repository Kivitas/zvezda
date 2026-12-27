"""Shared message types for ZVEZDA.

This module is the in-process contract every subsystem uses. It mirrors
proto/zvezda.proto (the wire format). Do not change field names without
updating CONTRACTS.md, the proto and the UI.

Time is always integer microseconds on the common (aligned) timeline.
All models are driven by message time, never wall-clock time.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any, Union

SCHEMA_VERSION = 1


class SourceKind(str, Enum):
    SIM = "SIM"
    HW = "HW"
    FPGA = "FPGA"
    GROUND = "GROUND"  # produced by ground-segment processing (twin, anomaly, autopsy)


class Severity(str, Enum):
    INFO = "INFO"
    LOW = "LOW"
    MEDIUM = "MEDIUM"
    HIGH = "HIGH"
    CRITICAL = "CRITICAL"


class Mode(str, Enum):
    BOOT = "BOOT"
    NOMINAL = "NOMINAL"
    DEGRADED = "DEGRADED"
    SAFE = "SAFE"
    SURVIVAL = "SURVIVAL"


# ---------------------------------------------------------------- payloads
@dataclass(frozen=True)
class ThermalReading:
    """A measured temperature from a probe or IR pixel group."""
    node: str          # thermal node id, e.g. "regulator"
    temp_c: float
    TYPE = "thermal"


@dataclass(frozen=True)
class PowerReading:
    """A measured power channel (INA226-style)."""
    channel: str       # load group / rail id, e.g. "bus_5v"
    voltage_v: float
    current_a: float
    power_w: float
    TYPE = "power"


@dataclass(frozen=True)
class LoadCommand:
    """Commanded power for a load group (what the operator / mode logic asked for)."""
    group: str
    power_w: float
    TYPE = "load_cmd"


@dataclass(frozen=True)
class TwinPrediction:
    """Twin estimate for one node at the envelope time, plus 90 % band."""
    node: str
    temp_c: float
    band_lo_c: float
    band_hi_c: float
    horizon_s: float = 0.0  # 0 = now-cast; >0 = forecast this many seconds ahead
    TYPE = "prediction"


@dataclass(frozen=True)
class Residual:
    """measured - predicted for one channel."""
    channel: str       # e.g. "thermal.regulator" or "power.bus_5v"
    value: float       # raw residual in channel units
    sigma: float       # model + sensor std dev used
    whitened: float    # prewhitened, standardised residual
    TYPE = "residual"


@dataclass(frozen=True)
class Event:
    """PUS S5-style event report. Anomaly detections, FDIR actions, faults."""
    code: str          # e.g. "ANOM_CUSUM", "PLAUS_STUCK", "FDIR_LOAD_SHED", "FAULT_INJECTED"
    severity: Severity
    subsystem: str     # e.g. "power", "thermal", "sonar", "fdir"
    channel: str       # channel that triggered, "" if none
    message: str
    level: str = ""    # FDIR level "L0".."L3", "" if n/a
    data: dict[str, Any] = field(default_factory=dict)
    TYPE = "event"


@dataclass(frozen=True)
class ModeChange:
    from_mode: Mode
    to_mode: Mode
    reason: str
    TYPE = "mode"


@dataclass(frozen=True)
class Housekeeping:
    """PUS S3 periodic parameter set."""
    params: dict[str, float]
    TYPE = "housekeeping"


@dataclass(frozen=True)
class TcReport:
    """PUS S1 telecommand verification report."""
    tc_id: int
    stage: str         # "ACCEPTED" | "REJECTED" | "STARTED" | "COMPLETED" | "FAILED" | "ARMED" | "EXPIRED"
    detail: str = ""
    TYPE = "tc_report"


@dataclass(frozen=True)
class IncidentNotice:
    """Notifies that an autopsy report was created/updated (full report via API)."""
    incident_id: str
    title: str
    severity: Severity
    TYPE = "incident"


Payload = Union[
    ThermalReading, PowerReading, LoadCommand, TwinPrediction, Residual,
    Event, ModeChange, Housekeeping, TcReport, IncidentNotice,
]

PAYLOAD_TYPES: dict[str, type] = {
    cls.TYPE: cls for cls in (
        ThermalReading, PowerReading, LoadCommand, TwinPrediction, Residual,
        Event, ModeChange, Housekeeping, TcReport, IncidentNotice,
    )
}


# ---------------------------------------------------------------- envelope
@dataclass(frozen=True)
class Envelope:
    source_id: str
    kind: SourceKind
    seq: int
    t_aligned_us: int
    payload: Payload
    t_sample_device_us: int = 0
    t_host_rx_us: int = 0
    sync_uncertainty_us: int = 0
    replayed: bool = False
    schema_version: int = SCHEMA_VERSION

    @property
    def type(self) -> str:
        return self.payload.TYPE

    def to_dict(self) -> dict[str, Any]:
        """JSON-friendly dict. This is exactly what the WebSocket sends."""
        p = asdict(self.payload)
        for k, v in list(p.items()):
            if isinstance(v, Enum):
                p[k] = v.value
        return {
            "schema_version": self.schema_version,
            "source_id": self.source_id,
            "kind": self.kind.value,
            "replayed": self.replayed,
            "seq": self.seq,
            "t_sample_device_us": self.t_sample_device_us,
            "t_host_rx_us": self.t_host_rx_us,
            "t_aligned_us": self.t_aligned_us,
            "sync_uncertainty_us": self.sync_uncertainty_us,
            "type": self.type,
            "payload": p,
        }

    @staticmethod
    def from_dict(d: dict[str, Any]) -> "Envelope":
        cls = PAYLOAD_TYPES[d["type"]]
        p = dict(d["payload"])
        if cls is Event:
            p["severity"] = Severity(p["severity"])
        elif cls is IncidentNotice:
            p["severity"] = Severity(p["severity"])
        elif cls is ModeChange:
            p["from_mode"] = Mode(p["from_mode"])
            p["to_mode"] = Mode(p["to_mode"])
        return Envelope(
            source_id=d["source_id"],
            kind=SourceKind(d["kind"]),
            seq=d["seq"],
            t_aligned_us=d["t_aligned_us"],
            payload=cls(**p),
            t_sample_device_us=d.get("t_sample_device_us", 0),
            t_host_rx_us=d.get("t_host_rx_us", 0),
            sync_uncertainty_us=d.get("sync_uncertainty_us", 0),
            replayed=d.get("replayed", False),
            schema_version=d.get("schema_version", SCHEMA_VERSION),
        )


class Stage:
    """A pure processing stage: output depends only on the ordered input stream.

    Stages must not read wall-clock time or unseeded randomness.
    """

    def process(self, env: Envelope) -> list[Envelope]:  # pragma: no cover - interface
        raise NotImplementedError

    def reset(self) -> None:  # pragma: no cover - interface
        pass
