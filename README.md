# ZVEZDA

ZVEZDA is an open-source miniature spacecraft test rig with a live digital twin. The rig senses its
surroundings, measures its own heat and power, and compares itself with a physics model. It is meant to
detect faults early, protect itself without help from the host, and explain afterwards what happened.

Stage 0 and Stage 1 of the plan are in simulation. The rig is not built yet.

## Honest framing

- **The sensor suite is a proximity-operations analogue.** Ultrasonic sonar needs air and would not work
  in space. It is a cheap lab stand-in for short-range sensing. LiDAR and radar are real flight sensor
  types, at hobby grade.
- **The rig is in lab air.** In orbit, heat leaves by radiation. On a bench, it leaves by convection and
  through the mounts. The twin models both and says which one it is using.
- **Ground and onboard are separate.** The host PC plays the *ground segment*. The FPGA and ESP32 boards
  play the *spacecraft*. Anything safety-critical runs onboard, so heaters turn off even if the host
  crashes or loses its link.

## Status

**Stage 0 to 1: simulation.** The foundations (message contracts, requirements, traceability, CI) and the
thermal and power vertical slice run in simulation with no hardware. Hardware stages are planned, not
started. See [docs/plan.md](docs/plan.md) for the full plan and stage ladder.

## Quick start

Requirements: Python 3.12 or newer, Node 22 for the UI, and GNU make. Docker is optional.

```sh
# Run the test suite
cd core && python -m pytest
# or, from the repository root
make test

# Start the simulation (placeholder: prints the two commands for now)
make sim
#   terminal 1:  make core   (API on http://localhost:8000)
#   terminal 2:  make ui     (UI on http://localhost:5173)

# Regenerate the requirements traceability matrix
make trace
```

The UI and the simulation runner are not complete yet, so `make sim` is a placeholder.

To start the broker, the core API and the UI with Docker, see `docker-compose.yml`. The MQTT broker needs a
password file first; see [deploy/mosquitto/README.md](deploy/mosquitto/README.md).

## Repository layout

```
requirements/   Requirement IDs (ZV-*) as YAML; source for the traceability matrix
proto/          Protobuf schema for messages (mirrors core/zvezda/messages.py)
core/           Python package `zvezda`: twin, anomaly, FDIR, autopsy, TC, recorder, API; tests in core/tests
config/         Versioned calibrations and thresholds (thermal, autopsy signatures)
scenarios/      Scenario definitions (faults, orbit profiles)
ui/             Mission Control web UI (React, Three.js)
docs/           Plan, ADRs, timing, FMECA, modes, safety, traceability matrix
tools/          Repository tools (traceability.py)
deploy/         Broker configuration (Mosquitto)
.github/        CI workflow
.devcontainer/  Dev container for VS Code and GitHub Codespaces
CONTRACTS.md    Interfaces every workstream must keep to
```

## Documentation

- [docs/plan.md](docs/plan.md): the project plan (goals, architecture, FDIR, build stages).
- [CONTRACTS.md](CONTRACTS.md): integration contracts between the parts of the code.
- [docs/adr/](docs/adr/): architecture decision records.
- [docs/modes.md](docs/modes.md), [docs/timing.md](docs/timing.md), [docs/fmeca.md](docs/fmeca.md),
  [docs/safety.md](docs/safety.md).
- [docs/traceability.md](docs/traceability.md): requirement-to-test matrix (generated).
- [CONTRIBUTING.md](CONTRIBUTING.md): how to set up, test and send changes.

## Licence

- **Software** (`core/`, `ui/`, `tools/`, `deploy/`, and the rest of the code): Apache License 2.0. See [LICENSE](LICENSE).
- **Hardware designs** (KiCad, mechanical, BOM, FPGA board files): CERN-OHL-S-2.0. See [LICENSE-HW](LICENSE-HW).
- **Documentation** (this README, `docs/`, `CONTRIBUTING.md`): CC-BY-4.0. See [LICENSE-DOCS](LICENSE-DOCS).
