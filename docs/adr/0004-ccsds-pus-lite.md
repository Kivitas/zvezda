# ADR 0004: CCSDS Space Packets and PUS-lite services

Status: Accepted

## Context
The project mimics spacecraft practice for telemetry and commanding. Conventions matter for
teaching and for later reuse of tools. Full ECSS PUS is far too large for this rig.

## Decision
Use the CCSDS Space Packet primary header (APID, sequence flags, 14-bit count, length), a
secondary header with on-board time, and a CRC-16/CCITT-FALSE trailer. Implement a small subset
of PUS services: S1 acceptance and execution reports, S5 events, and telecommand handling.

## Consequences
- The packet codec in `zvezda.ccsds` is testable against fixed byte vectors.
- Only the services listed in the design are implemented; others are out of scope.
- Hazardous telecommands use arm and execute (ZV-CMD-001).
