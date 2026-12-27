"""One envelope per payload type, shared by the wire-format and recording tests."""
from zvezda.messages import (
    Envelope,
    Event,
    Housekeeping,
    IncidentNotice,
    LoadCommand,
    Mode,
    ModeChange,
    PowerReading,
    Residual,
    Severity,
    SourceKind,
    TcReport,
    ThermalReading,
    TwinPrediction,
)

EVENT_DATA = {
    "stat": 6.5, "threshold": 5.0, "direction": "+", "first_t_us": 1_800_000_000_123_456,
    "flag": True, "none": None, "whole_float": 3.0, "count": 0,
    "event_ids": [1, 2.5, "x", [False, 7]], "nested": {"a/b~c": {"n": -4}, "empty": {}, "list": []},
}


def sample_envelopes() -> list[Envelope]:
    payloads = [
        (SourceKind.SIM, ThermalReading("regulator", 41.25)),
        (SourceKind.HW, PowerReading("bus_5v", 5.01, 0.4, 2.004)),
        (SourceKind.GROUND, LoadCommand("heater_1", 1.5)),
        (SourceKind.GROUND, TwinPrediction("fpga", 30.0, 28.5, 31.5, 900.0)),
        (SourceKind.GROUND, Residual("thermal.fpga", -0.3, 0.2, -1.5)),
        (SourceKind.FPGA, Event("ANOM_CUSUM", Severity.HIGH, "thermal", "thermal.fpga", "drift \u00b0C",
                                "L1", EVENT_DATA)),
        (SourceKind.SIM, ModeChange(Mode.NOMINAL, Mode.SAFE, "host lost")),
        (SourceKind.HW, Housekeeping({"uptime_s": 12.0, "vbat": 3.9})),
        (SourceKind.SIM, TcReport(7, "ACCEPTED", "ok")),
        (SourceKind.GROUND, IncidentNotice("INC-1", "Regulator heating", Severity.CRITICAL)),
    ]
    return [
        Envelope(
            source_id=f"test.{p.TYPE}", kind=kind, seq=i, t_aligned_us=1_000_000 + i * 100_000,
            payload=p, t_sample_device_us=500 + i, t_host_rx_us=900 + i, sync_uncertainty_us=i,
        )
        for i, (kind, p) in enumerate(payloads)
    ]
