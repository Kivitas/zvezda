# Mode state machine

Source: `docs/plan.md` section 4.1. Modes are the values of `messages.Mode`. Transitions are
guarded, logged as PUS S5 events, and leaving SAFE needs a ground telecommand.

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> NOMINAL: self-test ok
    BOOT --> SURVIVAL: self-test fail
    NOMINAL --> DEGRADED: fault isolated, mission continues
    DEGRADED --> NOMINAL: ground command (recovery)
    NOMINAL --> SAFE: uncontained fault / host lost > 5 s
    DEGRADED --> SAFE: uncontained fault / host lost > 5 s
    SAFE --> NOMINAL: ground telecommand (guarded)
    SAFE --> SURVIVAL: battery / thermal critical
```

## Modes

- **BOOT:** self-test running.
- **NOMINAL:** all loads allowed.
- **DEGRADED:** a sensor or subsystem is isolated (for example marked untrusted in fusion); the mission continues.
- **SAFE:** non-critical loads shed, heaters off except survival heaters, high-rate telemetry off, beacon housekeeping on.
- **SURVIVAL:** minimum power; only the supervisor and housekeeping run.

## Notes on the diagram

- The ASCII diagram in plan section 4.1 does not say which state the SAFE entry comes from. Both
  NOMINAL and DEGRADED are drawn here, because an uncontained fault can occur in either.
- Exit from SAFE is drawn to NOMINAL through a ground telecommand, following the text of section 4.1.
  Confirm this with the FDIR owner before the ModeMachine guard is written.
- Related requirement: ZV-FDIR-002 (host telemetry lost for more than 5 s puts the rig into SAFE).
