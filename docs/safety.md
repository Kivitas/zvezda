# Safety

Source: `docs/plan.md` section 15. Safety-critical behaviour lives onboard (ADR 0006). The host
can advise, but it cannot override a hardware interlock.

## Heaters

- Fused supply and a current-limited PSU.
- A hardware thermal fuse that works independently of all software.
- The supervisor's limit checks (ZV-FDIR-001: heater power cut within 1 s of a limit breach).
- A watchdog that switches heaters off if telemetry or the host stops (ZV-FDIR-002: more than 5 s).

## Arm switch

- No real-hardware fault injection or heater command runs without a physical arm switch.
- Firmware enforces hard limits regardless of what the host sends.
- Hazardous telecommands use arm then execute, time out if not executed, and check interlocks
  (ZV-CMD-001).

## Batteries

- No LiPo on the rig at first. The battery is emulated.
- If a real pack is added later: protected pack, fire-safe bag, never left unattended.

## LiDAR

- Class 1 eye-safe only.

## Scope

These rules are for a lab test rig, not flight hardware. The project is not flight-qualified
(plan section 1, non-goals).
