# ZVEZDA

ZVEZDA is an open-source miniature spacecraft test rig with a live digital twin. The rig senses its
surroundings, measures its own heat and power, and compares itself with a physics model. It is meant to
detect faults early, protect itself without help from the host, and explain afterwards what happened.

Stage 0 and Stage 1 of the plan are in simulation, with onboard FDIR, post-event autopsy and
recording. The rig is not built yet.

![Mission Control, live view](ui/screenshots/live.png)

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

**Stages 0–2 complete in software; FPGA avionics box in progress.** The foundations (message contracts,
requirements, traceability, CI), the thermal and power vertical slice, the onboard fault supervisor, the
autopsy service and the run recorder run in simulation. Stage 2 adds ESP32-S3 firmware with the
supervisor ported to C, the heater/load board design, ground hardware ingest, a virtual rig, thermal
calibration and TVAC-lite, all verified against the virtual rig; bring-up on real hardware is pending.
See [docs/plan.md](docs/plan.md) for the full plan and stage ladder, and
[docs/plan-critique.md](docs/plan-critique.md) for the review that shaped it.

## Architecture at a glance

Data flows left to right. Each stage is a module in `core/zvezda`.

1. **Plant** (`sim/`): simulated thermal and power world, with injectable faults and scenarios.
2. **Onboard supervisor and TC** (`fdir/`, `tc/`): limit checks, plausibility checks, mode machine,
   load interlocks and telecommands. Runs without the host.
3. **Twin** (`twin/`): thermal network and power model that predicts what the rig should read.
4. **Anomaly** (`anomaly/`): detectors on the twin residuals.
5. **Correlator** (`anomaly/correlator.py`): groups detections into incidents.
6. **Autopsy** (`autopsy/`): ranks likely causes and writes a report that cites its evidence.
7. **Recorder and API** (`record/`, `api/`): writes MCAP recordings and serves HTTP and WebSocket to the UI.

## Quick start

Requirements: Python 3.12 or newer, Node 22 for the UI, and GNU make. Docker is optional.
Install the core package once with `python3 -m pip install -e "core[dev]"`, and the UI packages with
`cd ui && npm install`.

```sh
# Start the core API (http://localhost:8000) and the Mission Control UI (http://localhost:5173)
make sim
# then open http://localhost:5173 in a browser; Ctrl-C stops both

# Headless: run the CFS-1 scenario and write a recording and incident reports to recordings/tmp/
make cfs1

# Headless: replay that recording and check the outputs are bit-identical (ZV-SYS-003)
make replay

# Tests
make test        # pytest in core/
make test-ui     # vitest in ui/

# Lint and regenerate the requirements traceability matrix
make lint
make trace
```

`make core` and `make ui` start the two servers separately, in two terminals, if you prefer.

### Environment variables for the core API

Read by `core/zvezda/api/app.py` when the server starts:

| Variable | Meaning |
|---|---|
| `ZVEZDA_AUTOSTART` | Scenario to start on launch. Default `nominal`; set it empty to start none. |
| `ZVEZDA_SHORT_WARMUP` | `1` uses a 5-minute detector warm-up instead of the default 2 hours (one full orbit baseline fit after twin settling); start-up pre-roll is shorter but thermal false alarms are higher. Default `0`. |
| `ZVEZDA_RECORD` | `0` turns recording off. Default records each run to `recordings/tmp/<run_id>.mcap`. |
| `ZVEZDA_SPEED` | Initial simulation speed. Default `1` (real time). |

Example: `ZVEZDA_SHORT_WARMUP=1 ZVEZDA_SPEED=10 make sim`.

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
- [docs/plan-critique.md](docs/plan-critique.md): the independent critique of plan v1 that shaped plan v2.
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
