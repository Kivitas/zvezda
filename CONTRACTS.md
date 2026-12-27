# ZVEZDA — Integration contracts (current build: Stage 0 + Stage 1 in SIM)

Read `docs/plan.md` for the full design. This file holds the interfaces
every workstream must keep to. **Only touch files in your own area.**

## Python layout
- Package: `core/zvezda/` (import as `zvezda`; run tests with `cd core && python -m pytest`).
- Shared types: `core/zvezda/messages.py` — **do not edit** (owner: orchestrator). Ask if you need a change.
- Python 3.13, numpy, scipy, pytest, fastapi, uvicorn, mcap, protobuf, paho-mqtt are installed. No other deps without saying so in your report.
- Style: type hints, docstrings on public API, `ruff check` clean (line length 110).

## Areas and owners
| Area | Path | Public API (minimum) |
|---|---|---|
| Thermal / power / orbit twin | `core/zvezda/twin/`, `config/thermal/` | see "Twin API" |
| Anomaly engine | `core/zvezda/anomaly/` | see "Anomaly API" |
| Autopsy | `core/zvezda/autopsy/` | see "Autopsy API" |
| FDIR + telecommands | `core/zvezda/fdir/`, `core/zvezda/tc/` | see "FDIR API" |
| Wire formats + recording | `proto/`, `core/zvezda/ccsds/`, `core/zvezda/record/` | see "Wire API" |
| Sim runner, scenarios, pipeline, HTTP API | `core/zvezda/sim/`, `core/zvezda/pipeline.py`, `core/zvezda/api/`, `scenarios/` | wave 2 |
| UI | `ui/` | see "HTTP/WS API" |
| Repo/docs/CI | root files, `docs/` (not plan.md), `requirements/`, `tools/`, `.github/`, `.devcontainer/` | — |

## Time
Integer microseconds `t_us` on the aligned timeline. Models advance only from message time.
Physics step in SIM: 100 ms (10 Hz). Randomness: `numpy.random.Generator` passed in or built from an explicit seed.

## Twin API (`zvezda.twin`)
```python
net = ThermalNetwork.from_yaml(path)            # nodes, links, capacities, env params
net.nodes -> list[NodeSpec]                     # NodeSpec(id, name, subsystem, C_j_per_k, pos, size, limit_c, load_groups)
env = OrbitEnvironment(...) | LabEnvironment(...)
state = net.initial_state(T0_c=20.0)            # np.ndarray
state = net.step(state, dt_s, node_power_w: dict[str, float], env, t_s)   # stiff-safe (implicit)
temps = net.temps_c(state) -> dict[str, float]
fc = net.forecast(state, horizon_s, node_power_w, env, t_s, ensemble=...) -> dict[node, (mean, lo90, hi90)]
power = PowerModel.from_yaml(path); power.node_heat_w(load_cmds: dict[group, W], extra: dict[group, W]) -> dict[node, W]
```
Load groups map to nodes (a group dissipates heat into one or more nodes). `config/thermal/spacecraft.yaml` = orbit config; `config/thermal/lab_rig.yaml` = bench config. Node ids used by others: `fpga`, `regulator`, `battery`, `mcu`, `radio`, `panel_pz`, `panel_nz`, `structure`, `radiator` (more allowed).
Load groups used by others: `bus_5v`, `bus_3v3`, `heater_1`, `payload`.

A `TwinStage(Stage)` consumes `LoadCommand`, `PowerReading`, `ThermalReading` envelopes and emits `TwinPrediction` (now-cast + band) for each node every physics step, and `Residual` for each measured thermal node. Power residual = measured `PowerReading.power_w` − commanded total for that channel.

## Anomaly API (`zvezda.anomaly`)
- `Whitener` (AR(1), online, fitted on a warm-up window), `Cusum` (two-sided, k/h designed from target ARL0 in samples), `Ewma`, plausibility checks (`range`, `rate`, `stuck`, `seq_gap`).
- `AnomalyStage(Stage)`: consumes `Residual` (and raw readings for plausibility) → emits `Event` with codes `ANOM_CUSUM`, `ANOM_EWMA`, `PLAUS_RANGE`, `PLAUS_RATE`, `PLAUS_STUCK`, `PLAUS_SEQ_GAP`. `Event.data` includes `{"stat": float, "threshold": float, "direction": "+"|"-", "first_t_us": int}`.
- `IncidentCorrelator(Stage)`: groups events close in time and connected in the subsystem graph → emits `Event(code="INCIDENT_OPEN"|"INCIDENT_UPDATE"|"INCIDENT_CLOSE", data={"incident_id", "event_ids"...})`.

## Autopsy API (`zvezda.autopsy`)
- `FaultSignature` library (YAML in `config/autopsy/signatures.yaml`).
- `Autopsy.build(incident_events: list[Envelope], context: list[Envelope], meta: dict) -> IncidentReport`
- `IncidentReport.to_markdown()`, `.to_dict()` (JSON). Sections: measured facts, timeline, correlation, hypotheses (ranked, prob, evidence for/against), ground truth (only if provided and `reveal=True`), status.
- `score(reports, ground_truths) -> {top1, top3, confusion, calibration}`.

## FDIR API (`zvezda.fdir`, `zvezda.tc`)
- `ModeMachine` with modes in `messages.Mode` and guarded transitions; emits `ModeChange`.
- `Supervisor(Stage)` (onboard logic, firmware-equivalent): thermal limits, telemetry watchdog (host lost > 5 s → SAFE), load-shed → emits `LoadCommand`, `Event(code="FDIR_*", level="L1"/"L2")`, `ModeChange`.
- `TcService`: PUS-lite S1 reports, arm → execute (timeout 10 s), interlocks; emits `TcReport`.

## Wire API (`zvezda.ccsds`, `zvezda.record`, `proto/`)
- `proto/zvezda.proto` mirrors `messages.py`; `zvezda.ccsds.packet` encode/decode CCSDS Space Packet primary header + secondary time header + CRC-16/CCITT-FALSE.
- `zvezda.record.Recorder(path, header_meta)` writes MCAP (JSON-encoded envelope dicts, one channel per `type`); `Replayer(path)` yields `Envelope` with `replayed=True` and original `kind` kept. Header stores schema hash, git SHA, config hash, seed.

## HTTP / WS API (served by `zvezda.api`, port 8000)
| Method | Path | Body / result |
|---|---|---|
| GET | `/api/health` | `{"ok": true, "mode": "NOMINAL", "t_us": int, "running": bool}` |
| GET | `/api/model` | `{"nodes":[{"id","name","subsystem","pos":[x,y,z],"size":[x,y,z],"limit_c"}], "links":[{"a","b"}], "load_groups":[{"id","nodes":[...],"nominal_w"}]}` |
| GET | `/api/scenarios` | `[{"id","name","description","duration_s"}]` |
| POST | `/api/scenarios/{id}/run` | `{"seed": int?, "speed": float?}` → `{"run_id"}` |
| POST | `/api/sim/control` | `{"action": "pause"|"resume"|"reset", "speed": float?}` |
| POST | `/api/loads` | `{"group", "power_w"}` (what-if) |
| POST | `/api/faults` | `{"fault": str, "target": str, "magnitude": float, "duration_s": float?}` |
| POST | `/api/tc` | `{"command": str, "args": {}, "step": "arm"|"execute"}` → `{"tc_id"}` |
| GET | `/api/incidents` | `[{"incident_id","title","severity","t_us"}]` |
| GET | `/api/incidents/{id}` | `{"report": {...}, "markdown": str}` |
| GET | `/api/forecast?horizon_s=900` | `{node: {"mean","lo","hi"}}` |
| WS | `/ws/telemetry` | server sends `{"batch": [Envelope.to_dict(), ...]}` about 10×/s |

UI dev server proxies `/api` and `/ws` to `http://localhost:8000`.

---

# Stage 2 — Real thermal hardware (contracts)

Hardware isn't attached to the build container. Everything must be testable with
the **virtual rig** (a Python emulator that speaks exactly what the ESP32 speaks).

## Topology
- One ESP32-S3 "thermal node" (`node1`): DS18B20 probes on one 1-Wire bus, 2× INA226 (I²C) on
  `bus_5v` and `heater_1`, heater MOSFET (PWM, 1 kHz), physical ARM switch input (active-high,
  heater gate hardware-ANDed with it), hardware thermal fuse in series with the heater (not software-visible).
- Runs `firmware/lib/zv_supervisor` (C port of `core/zvezda/fdir/supervisor.py`) — the onboard FDIR.
  Heaters are driven ONLY by the supervisor's LOAD_CMD outputs.
- Optional wired sync pulse GPIO (input) for later; Wi-Fi NTP-style sync now.

## MQTT (Mosquitto, per-node credentials, see deploy/mosquitto)
Payload = one CCSDS Space Packet (binary, `core/zvezda/ccsds/packet.py` format: primary header,
8-byte µs time secondary header = device time, protobuf `zvezda.v1.Envelope`, CRC-16/CCITT-FALSE).
Firmware builds the protobuf with nanopb (`proto/zvezda.options` for nanopb sizes).
| Topic | Direction | Content |
|---|---|---|
| `zvezda/node1/tm` | node → ground | ThermalReading (source `hw.probe.<node>`), PowerReading (`hw.power.<group>`), Event (FDIR_*), ModeChange, Housekeeping (S3, 1 Hz: mode, arm_switch, wifi_rssi, heap, uptime_s, sync_offset_us) |
| `zvezda/node1/tc` | ground → node | TC envelope: LoadCommand (authorised), Housekeeping `{ground_heartbeat:1}` (1 Hz), `{mode_recover:1}`, `{time_sync_req: t_ground_us}` |
| `zvezda/node1/tc_ack` | node → ground | TcReport |
| `zvezda/node1/sync` | node → ground | Housekeeping `{t_ground_us, t_dev_rx_us, t_dev_tx_us}` reply to sync request |
Node ids for the lab rig come from `config/thermal/lab_rig.yaml`; probe ROM codes map to nodes in `config/hw/node1.yaml`.

## Ground HW ingest (`core/zvezda/hw/`)
- `MqttIngest` decodes packets → Envelope(kind=HW), aligns time: `TimeSync` (NTP-style, keep min-RTT
  samples, offset + drift by linear regression) → fills `t_aligned_us` and `sync_uncertainty_us`.
- HIL mode: `ZVEZDA_SOURCE=hw|sim|virtual` selects source for the runner/API. In hw/virtual mode the
  ground pipeline = TwinStage(lab_rig) → AnomalyStage → Correlator → Autopsy; the onboard supervisor
  runs on the node, so ground does NOT run Supervisor (it only mirrors mode from ModeChange).
- Telecommands from API → TcService (ground-side arm/execute + interlocks) → MQTT `tc` topic.

## Calibration and TVAC-lite (`core/zvezda/calib/`, `core/zvezda/tvac/`)
- `calibrate`: fit C, G, h (+ uncertainty) of the lab RC network to recorded heating/cooling MCAP runs → writes `config/calib/lab_rig.<date>.yaml` (versioned, hash cited by reports).
- `tvac`: OrbitEnvironment.external_heat_w for a chosen node → heater power profile (clipped to heater max, respects SAFE) → stream of authorised SET_LOAD telecommands.
