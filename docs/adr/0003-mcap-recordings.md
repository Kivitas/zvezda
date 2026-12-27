# ADR 0003: MCAP for recordings

Status: Accepted

## Context
Runs must be replayable and bit-identical in their anomaly events and reports (ZV-SYS-003).
Recordings should open in standard tools without custom readers.

## Decision
Record every envelope to MCAP, one channel per message type. Payloads are JSON-encoded envelope
dicts in this version. Each file header stores the proto schema hash, git SHA, config hash and
scenario seed.

## Consequences
- Foxglove and other MCAP readers can open the files for review.
- JSON payloads are larger and slower than protobuf; acceptable at the 10 Hz SIM rate.
- Replay yields envelopes with `replayed=True` and the original `kind` preserved.
- Recordings are not committed by default (see .gitignore).
