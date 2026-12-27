# ADR 0002: Protocol Buffers for the message schema

Status: Accepted

## Context
Messages cross several boundaries: MQTT, MCAP recordings, the HTTP/WebSocket API and the
FPGA/ESP32 side. SIM, HW and replay sources must produce identical message formats (ZV-SYS-002).

## Decision
Define envelopes and payloads once in `proto/zvezda.proto`. `core/zvezda/messages.py` mirrors
the same types for Python use. The schema hash is stored in every recording header.

## Consequences
- One schema, generated bindings for Python and TypeScript, and a stable hash for replay checks.
- Two definitions (proto and messages.py) must stay in step; a CI check should compare them.
- Fixed-layout binary payloads on the FPGA link remain separate (see ADR 0004).
