# ADR 0006: Onboard versus ground split of responsibilities

Status: Accepted

## Context
The host PC can crash, lose its link or be wrong. Heaters must still turn off in those cases.
The plan treats the rig as a spacecraft and the host as the ground segment.

## Decision
Safety-critical functions run onboard: the supervisor (FDIR L2) cuts heater power on a limit
breach (ZV-FDIR-001) and goes to SAFE after more than 5 s without host telemetry (ZV-FDIR-002).
Anomaly detection, autopsy, fusion and the UI run on the host (FDIR L3) and never gate safety.

## Consequences
- Onboard logic is smaller and has to be tested separately with the host disconnected.
- A firmware version of the supervisor on ESP32 covers the period before the FPGA exists.
- The host can advise but cannot override a hardware interlock.
