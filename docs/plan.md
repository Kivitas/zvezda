# ZVEZDA — Project Plan (v2)

> An open-source miniature spacecraft test rig with a live digital twin.
> It senses its surroundings (LiDAR, radar, sonar), measures heat and power, runs custom Verilog on an
> FPGA "avionics box", and compares itself against a physics model so it can **detect faults early,
> protect itself on its own, and explain afterwards what happened.**

---

## 0. Change log

### v2 — after the design review
| # | Review finding | What changed in this plan |
|---|---|---|
| 1 | Thermal model was for orbit, but the rig sits in lab air | Two environments, `orbit` and `lab` (§6.1). **TVAC-lite**: the heater board replays orbit heating on the real rig (§6.3) |
| 2 | No real fault management (FDIR) or modes | New §4: mode state machine, FDIR levels L0–L3, FMECA-lite table, an onboard supervisor that works with the host dead |
| 3 | Metrics were undefined and easy to game | §13: precise definitions, many randomised trials, distributions, detection-delay vs false-alarm curves |
| 4 | False-alarm statistics were not valid | Prewhitened residuals, thresholds set from a target average run length, ≥10 h clean runs on **real** hardware (§7) |
| 5 | Autopsy scoring was circular | Held-out test set, compound and unknown faults, confusion matrix, top-3 accuracy, calibration (§8) |
| 6 | Wi-Fi time sync claimed µs precision | Per-message sync uncertainty, written timing budget, wired sync pulse from the FPGA (§5.3) |
| 7 | FPGA's role was unclear; SEU "caught by CRC" was wrong | FPGA is the avionics box: echo timing, sensor reads, supervisor. SEUs handled by TMR + duplicate-and-compare (§3, §9 Stage 4) |
| 8 | Vertical slice was sonar | Slice is now thermal/power → residual → detection → event → graph → replay (§9 Stage 1) |
| 9 | Determinism and replay were assumed, not designed | Message-time-driven pure pipeline, seeded RNG, MCAP recordings with headers, schema versioning (§5.4) |
| 10 | 22 weeks was unrealistic | Re-planned to ~9–12 months part-time, with a scope ladder and a clear MVP (§9) |
| — | Missing aerospace conventions | CCSDS Space Packets + PUS-lite services (§5.1), requirements with IDs and traceability (§2), command safety and MQTT security (§5.5) |

### v1 — from the original pitch
Reframed "predicts anomalies" as measurable early detection; live thermal as a lumped RC network instead of CFD/FEM; GMAT dropped; Basilisk, ROS 2 and GNU Radio made optional; fully open FPGA toolchain; "self-destruction test" became the replayable **Cascading Failure Scenario (CFS-1)**; SIM-first; added data contracts, replay, testing, safety and risks.

---

## 1. Goals, non-goals and honest framing

### Goals
1. A **live 3D digital twin** of a physical (or fully simulated) rig.
2. A **thermal + power twin** that tracks the real hardware, predicts trends *with uncertainty bands*, and supports "what if" load changes.
3. **Early fault detection** that beats a limit alarm by a measured, statistically supported margin.
4. **Real fault management:** modes, layered FDIR, and an onboard supervisor that keeps the rig safe without the host.
5. **Real Verilog** in an FPGA avionics box: verified against a Python reference, formally checked where cheap, with SEU masking you can see in waveforms.
6. **Machine Autopsy** reports that separate measured facts, correlations and hypotheses, scored against hidden ground truth.
7. **Sensor fusion** of LiDAR + radar + sonar into one picture with confidence, blind spots and disagreements.
8. Everything works in **SIM mode with no hardware**; hardware is an upgrade.

### Non-goals
- Flight-qualified software or real space hardware.
- Hard real-time on the host PC. Determinism lives in the FPGA and in replay.
- ML-first anomaly detection (stretch only, compared fairly against the baseline).
- Live high-resolution 3D LiDAR.

### Honest framing (put this in the README)
- **The sensor suite is a proximity-operations analogue.** Ultrasonic sonar needs air and would not work in space; it is a cheap lab stand-in for short-range sensing. LiDAR and radar are real flight sensor types, at hobby grade.
- **The rig is in lab air.** In orbit, heat leaves by radiation; on a bench, by convection and through the mounts. The twin models both and says which one it is using.
- **Ground vs onboard.** The host PC plays the *ground segment*. The FPGA and ESP32s are the *spacecraft*. Anything safety-critical runs onboard.

---

## 2. Requirements and traceability

Every requirement has an ID, a verification method (**T**est, **A**nalysis, **I**nspection, **D**emo) and a linked test. CI generates `docs/traceability.md` from YAML.

| ID | Requirement | Method |
|---|---|---|
| ZV-SYS-001 | All features run in SIM mode with no hardware, started with one command | D |
| ZV-SYS-002 | SIM, HW and replay sources produce identical message formats | T |
| ZV-SYS-003 | A run replayed from recording gives bit-identical anomaly events and reports | T |
| ZV-TH-001 | In `lab` mode, the thermal twin tracks calibrated HW nodes within ±1.5 °C (steady state) | T |
| ZV-TH-002 | Temperature predictions include a 90 % uncertainty band | I/T |
| ZV-FDIR-001 | The onboard supervisor cuts heater power within 1 s of a limit breach, with the host disconnected | T |
| ZV-FDIR-002 | Loss of host telemetry for > 5 s puts the rig into SAFE mode | T |
| ZV-FDIR-003 | A single injected register bit flip in a TMR-protected path does not change outputs | T (+formal) |
| ZV-DET-001 | Detection meets the delay/false-alarm targets in §13 | T/A |
| ZV-AUT-001 | Autopsy reports cite telemetry, config hash and git SHA for every claim | I |
| ZV-CMD-001 | Hazardous telecommands need arm + execute in two steps, and are checked against interlocks | T |
| ZV-SEC-001 | The MQTT broker rejects anonymous clients; each node has its own credentials and topic ACL | T |

(The full list lives in `requirements/*.yaml`; this table is the starting set.)

---

## 3. Architecture

```
┌──────────────────────────────────── SPACE SEGMENT (the rig) ────────────────────────────────────┐
│                                                                                                  │
│  ESP32 "remote terminals" (Wi-Fi)              FPGA "avionics box" (wired)                       │
│  ├─ MLX90640 thermal camera (calib on ESP32)    ├─ Ultrasonic echo timing (µs capture)           │
│  ├─ mmWave radar module (UART parse)            ├─ Temp probes + INA226 power monitors (I²C)     │
│  └─ extra probes on far parts of the frame      ├─ Timestamp unit + sync pulse out to ESP32s     │
│                                                 ├─ Filtering, plausibility, CUSUM (FDIR L0)      │
│  2D LiDAR → host USB (or node)                  ├─ SUPERVISOR: watchdog, thermal limits,         │
│                                                 │   load-shed and heater cutoff (FDIR L1/L2)     │
│                                                 ├─ TMR + duplicate-and-compare on key registers  │
│                                                 └─ CCSDS packets over UART/USB to host           │
│                                                                                                  │
│  Heater/load board ← switched only through the supervisor, with a hardware thermal fuse          │
└──────────────────────────────────────────┬───────────────────────────────────────────────────────┘
                                           ▼
┌──────────────────────────────── GROUND SEGMENT (host, Python) ──────────────────────────────────┐
│  Ingest (serial CCSDS + MQTT) → time alignment → message bus                                    │
│   ├─ Twin models (thermal RC orbit/lab, power, orbit environment, sensor models)                │
│   ├─ Anomaly engine (residuals, innovations, CUSUM/EWMA, correlation)       = FDIR L3           │
│   ├─ Fusion engine (occupancy grid, disagreement, blind spots)                                   │
│   ├─ Scenario engine (faults, CFS-1, TVAC-lite profiles)                                         │
│   ├─ Autopsy engine (rule base + scoring)                                                        │
│   ├─ TC service (PUS-lite, arm/execute, interlocks)                                              │
│   └─ Recorder (MCAP) / Replayer                                                                  │
│  FastAPI: REST + WebSocket                                                                       │
└──────────────────────────────────────────┬───────────────────────────────────────────────────────┘
                                           ▼
┌──────────────────────────── ZVEZDA MISSION CONTROL (React + Three.js) ──────────────────────────┐
│ 3D twin · thermal map + bands · telemetry & residuals · event timeline · mode/FDIR panel ·       │
│ fault lab · HIL panel · incident reports · VCD viewer · sonar/radar scopes · fusion view         │
└──────────────────────────────────────────────────────────────────────────────────────────────────┘
```

### Design rules
- **Safety lives onboard.** The host can crash, lose Wi-Fi or be wrong; heaters still turn off.
- **Pluggable sources.** SIM, HW and replay emit the same packets; the rest of the system cannot tell them apart.
- **Time comes from messages, not the wall clock** (§5.4).
- **Before Stage 4 (no FPGA yet)**, an ESP32 runs a *firmware* version of the supervisor with the same interface, so FDIR works from Stage 2.

---

## 4. Modes and fault management (FDIR)

### 4.1 Mode state machine
```
BOOT ──self-test ok──▶ NOMINAL ──fault isolated, mission continues──▶ DEGRADED
  │                       │  ▲                                           │
  │ self-test fail        │  └──────── ground command (recovery) ◀───────┤
  ▼                       ▼                                              ▼
SURVIVAL ◀── battery/thermal critical ── SAFE ◀── uncontained fault / host lost > 5 s
```
- **NOMINAL:** all loads allowed.
- **DEGRADED:** a sensor or subsystem is isolated (for example marked untrusted in fusion); mission continues.
- **SAFE:** non-critical loads shed, heaters off except survival heaters, high-rate telemetry off, beacon housekeeping on.
- **SURVIVAL:** minimum power; only the supervisor and housekeeping run.
- Transitions are guarded, logged as PUS S5 events and need a ground telecommand to leave SAFE.

### 4.2 FDIR levels
| Level | Where | Example | Response time |
|---|---|---|---|
| L0 | In the unit (FPGA module) | Plausibility check flags a stuck sonar reading | One sample |
| L1 | Subsystem | Sonar channel isolated; fusion excludes it | < 100 ms |
| L2 | Onboard supervisor | Thermal limit or parasitic load → shed loads, go to SAFE | < 1 s |
| L3 | Ground (host) | Twin residual drift → early warning, autopsy, operator decides | seconds–minutes |

### 4.3 FMECA-lite (starter table; full table in `docs/fmeca.md`)
| Failure mode | Effect | Detection | Isolation | Recovery |
|---|---|---|---|---|
| Sonar stuck-at | Wrong range in fusion | L0 stuck-value check | L1 exclude channel | Re-enable after N good samples |
| Temp probe drift | Wrong thermal picture | L3 residual vs twin + IR cross-check | Mark probe untrusted | Recalibrate / use IR value |
| Parasitic load on 5 V | Extra heat, battery drain | L2 power vs commanded load; L3 power residual | Switch off suspected load group | Bisect load groups on ground command |
| Degraded heatsink contact | Hotspot | L3 thermal residual (power normal) | — | Reduce load on that node |
| Host link lost | No ground control | L2 telemetry watchdog | — | SAFE, wait for contact |
| SEU in pipeline register | Corrupt sample | TMR voter mismatch / duplicate-compare | Voter masks it | Scrub/reset register, S5 event |
| Heater stuck on | Over-temperature | L2 limit check; hardware fuse as last resort | Cut heater power rail | Ground inspection |

---

## 5. Data, telemetry and commands

### 5.1 Packets: CCSDS Space Packets + PUS-lite
- **On the wire (FPGA ↔ host and ESP32 ↔ host):** CCSDS Space Packet primary header (APID, sequence flags, 14-bit sequence count, length), a secondary header with on-board time, a Protobuf or fixed-layout payload, and a CRC-16.
- **Host-side services (PUS-lite):**
  - **S1** telecommand acceptance and execution reports
  - **S3** housekeeping (periodic parameter sets)
  - **S5** event reports (faults, mode changes, anomaly flags)
  - **S12** on-board parameter monitoring (= the plausibility layer)
  - **S19** event-action (= the automatic response that triggers safe mode)
- Inside the host, messages are Protobuf envelopes on MQTT topics `zvezda/<apid>/<service>`.
- A **telemetry dictionary** (name, APID, units, limits, Q-format) is generated from `proto/` and shown in docs and the UI.

### 5.2 Envelope fields
```proto
message Envelope {
  uint32 schema_version      = 1;
  string source_id           = 2;   // "fpga.sonar.front", "sim.thermal"
  SourceKind kind            = 3;   // SIM | HW | FPGA  (original source, never overwritten)
  bool   replayed            = 4;
  uint32 seq                 = 5;
  uint64 t_sample_device_us  = 6;   // device clock
  uint64 t_host_rx_us        = 7;
  uint64 t_aligned_us        = 8;   // best estimate on the common timeline
  uint32 sync_uncertainty_us = 9;
  oneof payload { ... }              // PointCloud, RadarTargets, RangeReading, ThermalFrame,
                                     // PowerReading, FpgaFrame, Housekeeping, Event, TcReport
}
```
Rules: never reuse a field number; old recordings must still decode (CI test against stored files).

### 5.3 Time sync and timing budget
- **FPGA wired sensors:** stamped by the FPGA counter. µs-level.
- **ESP32 over Wi-Fi:** NTP-style offset estimate (keep the lowest-round-trip samples) plus drift by linear regression. Expect **~1–10 ms** uncertainty with occasional spikes; every message reports it.
- **Wired sync pulse (PPS-style GPIO)** from the FPGA to each ESP32 brings them to well under 1 ms. Offset is measured and plotted.
- **Budget:** at 1 m/s object speed, 10 ms ≈ 1 cm, which is fine for this rig. Thermal signals change over seconds, so ms errors don't matter there. This budget is written in `docs/timing.md`.

### 5.4 Determinism and recording
- All models are driven by **message time**, never wall-clock time. RNGs are seeded per scenario.
- Anomaly, fusion and autopsy stages are **pure functions of the ordered input stream**: same input, same output.
- Recordings use **MCAP** (opens in Foxglove). Each file header stores proto schema hash, git SHA, config hash and scenario seed.
- **Configuration management:** thermal C/G values, thresholds and calibrations are versioned files; every report cites the config hash.

### 5.5 Command safety and security
- Hazardous telecommands (heater on, load switches, fault injection on HW) use **arm → execute**, time out if not executed, and are checked against interlocks (mode, temperature limits, physical arm switch).
- Every telecommand gets S1 acceptance and execution reports.
- Mosquitto: no anonymous access; per-node credentials and topic ACLs; bound to the local network; TLS optional. Nodes can only publish their own APIDs; only the TC service can publish commands.

---

## 6. Models

### 6.1 Thermal twin
- Lumped RC network, ~8–15 nodes, sharing a node graph with the 3D model.
- **Two environments:**
  - `orbit`: radiation to space (σεA(T⁴ − T_space⁴)), sun / albedo / Earth-IR heating, eclipse.
  - `lab`: convection to room air (h ≈ 5–10 W/m²K as a starting value, fitted), conduction into mounts, radiation to room.
- **Solver:** the network is stiff (small regulator next to large structure) and has T⁴ terms → implicit BDF solver (SciPy `solve_ivp`, method BDF/Radau), or matrix exponential for the linearised part.
- **Uncertainty:** a parameter ensemble (or an unscented Kalman filter estimating C and G online) produces 90 % bands on 5/15/60-minute predictions. Without bands, long predictions are not shown.

### 6.2 Power twin
Loads per subsystem; battery state of charge, voltage and internal resistance heating. On HW, the battery is a **bench supply + series resistor + electronic load** emulation; battery faults are SIM-only unless emulated this way (stated in the UI).

### 6.3 TVAC-lite: orbit on the bench
The orbit environment model calculates how much heat each node *would* receive in orbit, and the heater board reproduces that profile on the real rig (eclipse = heaters down, sun = heaters up). The `lab` twin tracks the real response. This is the same idea as a thermal balance test, and it joins SIM and HW into one story.

### 6.4 Calibration
Fit C, G and h to real heating/cooling curves from the heater board (least squares; report parameter uncertainty). Optionally compare against an offline Elmer FEM model of the board.

### 6.5 Sensor models (match the real modules)
| Sensor | Real-world behaviour the simulator must include |
|---|---|
| HC-SR04 / JSN-SR04T ultrasonic | Wide cone, ring-down, minimum range (~20–25 cm for JSN-SR04T), multipath ghosts, cross-talk if fired together (→ staggered firing schedule) |
| MLX90640 thermal camera | ~4–8 Hz realistic, ~±1.5 °C accuracy, emissivity errors on shiny metal/solder (→ Kapton or emissivity-tape targets), float-heavy calibration on ESP32 |
| mmWave radar | **Module named before simulating.** LD2410: presence + distance gates only; LD2450: up to 3 targets with x, y, speed; TI IWR-class: point clouds. The simulator outputs exactly what the chosen module does |
| 2D LiDAR (RPLIDAR A1-class) | ~5–10 Hz scans, range noise, dropouts on dark/shiny surfaces; tilt-scan 3D takes seconds and is a stretch goal |
| Temp probes / INA226 | Noise, quantisation, self-heating, lag |

---

## 7. Anomaly engine

Layered and explainable:
1. **Plausibility (S12):** range, rate of change, stuck value, sequence gaps. Runs onboard.
2. **Residuals:** measured − twin prediction for every thermal and power channel; Kalman innovations for fusion.
3. **Whitening:** residuals are autocorrelated. Prewhiten with an AR(1) model (or use innovation sequences) *before* any statistics.
4. **Change detection:** CUSUM and EWMA on whitened residuals. Parameters (k, h) are chosen from a **target in-control average run length** (time between false alarms), not from "nσ".
5. **Correlation:** anomalies close in time and connected in the subsystem graph merge into one incident.
6. **Source tagging:** every detection records *which channel* fired first (power vs thermal vs consistency), so we never credit the twin for what a power monitor saw directly.

Statistical rules:
- Report σ as model + sensor uncertainty, with its source.
- Zero false alarms in one hour only proves < 3 per hour (95 %). Claims need long runs: accelerated SIM runs **and ≥ 10 h clean runs on real hardware**, because real data has drift, emissivity effects and Wi-Fi gaps that SIM noise does not.

---

## 8. Machine Autopsy

### 8.1 Report format
```text
ZVEZDA INCIDENT REPORT #0042        t0 = 00:14:32.180   mode: NOMINAL → SAFE
EVENT: THERMAL ANOMALY — Power distribution — Severity: HIGH
config 3f9a1c · git 8d21e07 · recording run-2027-03-14-02.mcap

MEASURED (facts; each links to a graph)
- Regulator node 61.4 °C vs twin 48.9 °C ± 2.1 °C (90 % band)
- Bus power 7.9 W vs commanded 6.2 W (+27 %)               ← first channel to fire
- Probe 3 vs IR array: 4.8 °C apart (IR accuracy ±1.5 °C; emissivity target in place)

TIMELINE
- t0−41 s  power CUSUM alarm (L3)
- t0       thermal CUSUM alarm (L3)
- t0+12 s  supervisor load-shed, SAFE mode (L2, S19 event-action)
- naive 70 °C limit alarm: would have fired at t0+96 s

CORRELATION (seen together; not proof)
- No commanded load change in the window

HYPOTHESES (ranked, score 0–1, evidence for / against)
1. Parasitic load on 5 V rail      0.71   for: power + heat agree      against: —
2. Degraded heatsink contact       0.18   for: thermal residual       against: doesn't explain power
3. Probe 3 drift                   0.06   for: disagreement           against: IR also shows rise
   UNKNOWN                         0.05

GROUND TRUTH (SIM/challenge only, revealed after finalising): parasitic_load(5V, 1.7 W)
STATUS: INVESTIGATION REQUIRED — Root cause: NOT CONFIRMED
```

### 8.2 Ranking method
Each fault in the library has a **signature**: which residuals move, in which direction, in what order, and which don't move. Scores come from a naive-Bayes model over these signature features, with an explicit `UNKNOWN` class when nothing matches well. Scores are probabilities and are checked for calibration.

### 8.3 Scoring (not circular)
- Tune on a training set of scenarios; score on a **held-out test set** written separately, including:
  - **compound faults** (two at once),
  - faults **near the detection floor**,
  - faults **outside the library**, which should be labelled `UNKNOWN`.
- Report a **confusion matrix**, top-1 and top-3 accuracy, and a calibration plot.

---

## 9. Build plan (~9–12 months, one person part-time)

Each stage ends with a recordable demo. Hardware for the core story arrives early.

### Scope ladder
- **MVP (must):** thermal/power twin (orbit + lab), heater board + probes + INA226, anomaly engine, FDIR + modes with firmware supervisor, autopsy, CFS-1, replay, Mission Control core panels.
- **Core (should):** FPGA avionics box with supervisor, echo timing, TMR, formal checks; ultrasonic sensors; TVAC-lite; MCAP/Foxglove.
- **Extended (could):** LiDAR + occupancy grid fusion, radar, thermal camera overlay, sonar/radar scopes.
- **Stretch:** Kalman tracker, LiDAR 3D tilt scans, exploded view, live logic-probe stream, Verilator-in-the-loop in the UI, Basilisk, ML detector, WebGPU.

### Stage 0 — Foundations (weeks 1–2)
Repo, `proto/` + CCSDS header code, requirements YAML + traceability generator, CI, docker-compose (secured Mosquitto + core + ui), MCAP recorder/replayer, initial ADRs, licence files, 3-minute demo script.
**Exit:** `make sim` starts everything; a recorded file replays into a placeholder page.

### Stage 1 — Thermal/power vertical slice in SIM (weeks 3–6)
3-node RC model (unit-tested against the analytical solution) → residual → whitening → CUSUM → S5 event → live graph with anomaly marker → replay gives identical events. Then grow to the full node network, orbit environment, power model and uncertainty bands. Minimal 3D spacecraft with thermal colouring.
**Exit:** a 10-minute SIM orbit with eclipse and an injected parasitic load is detected, shown and replayed bit-identically.

### Stage 2 — Real thermal hardware (weeks 7–12)
ESP32 + DS18B20/NTC probes + INA226 + heater/load board (KiCad, with hardware thermal fuse and physical arm switch). Firmware supervisor (watchdog, limits, load shed). Calibration of C/G/h. `lab` environment twin. TVAC-lite profile playback.
**Exit:** the twin tracks the real rig within ZV-TH-001 through a TVAC-lite orbit profile; pulling the host cable sends the rig to SAFE.

### Stage 3 — FDIR, fault lab, autopsy, CFS-1 (weeks 13–18)
Mode state machine, PUS-lite services, arm/execute telecommands, fault library on SIM and HW, autopsy rule base + scoring, CFS-1 scenario on both SIM and HW, ≥ 10 h clean HW runs for false-alarm rate.
**Exit:** CFS-1 runs end to end on real hardware; metrics in §13 measured and published with curves. **This is the MVP release (v0.1).**

### Stage 4 — FPGA avionics box (weeks 19–30)
Given real time, because this is the strongest differentiator. Board: iCEBreaker (iCE40UP5K) to start; ULX3S (ECP5) if utilisation passes ~70 %.

| Module | Purpose |
|---|---|
| `uart`, `i2c_master` | Host link; probes and INA226 |
| `echo_timer` | µs capture of ultrasonic echoes, staggered trigger schedule |
| `timestamp_unit`, `sync_pulse` | Common clock; PPS-style pulse to ESP32s |
| `ccsds_framer` + `crc16` | Space Packets to host |
| `median3`, `fir` (DSP blocks), `ewma`, `fixed_mul_q` | Fixed-point filtering |
| `plausibility` | L0 checks (S12) |
| `cusum_detector` | Hardware change detection on a residual stream |
| `supervisor` | Watchdog, limits, load-shed, heater cutoff (L1/L2), owns the load switches |
| `tmr_voter`, `dup_compare` | SEU masking/detection on supervisor and pipeline registers |
| `fault_injector` | Debug-only bit flips to demonstrate masking |
| `logic_probe` | Capture buffer in SPRAM → VCD download |

Verification:
- cocotb + Verilator vs Python golden models; utilisation and timing reports per commit, plotted over time; per-module resource budget.
- **SymbiYosys formal proofs** on `crc16`, `ccsds_framer`, `tmr_voter` and the supervisor's "heater off when over limit" property.
- **Bit-exact claim, stated precisely:** in *replay-injection mode*, a recorded stream is fed in over UART on a fixed schedule and outputs are captured. Python model, Verilator and FPGA must match exactly. Live asynchronous inputs are not expected to be bit-exact.
- The FPGA supervisor replaces the firmware supervisor behind the same interface.

**Exit:** replay-injection bit-exact on all three; injected SEU masked and visible in the waveform; supervisor cuts heaters with host and ESP32 both disconnected.

### Stage 5 — Perception and fusion (weeks 31–40)
Ultrasonic array (FPGA-timed), LiDAR, 2D occupancy grid with confidence, blind spots and disagreement heatmap. Radar and thermal camera if time allows. LiDAR sector minimum ranges are sent from the host to the FPGA so `fusion_vote` has all three inputs.
**Exit:** sonar stuck-at fault detected at L0, isolated at L1 (DEGRADED mode), visible in the fusion view.

### Stage 6 — Mission Control polish and release (weeks 41–48)
All panels, performance tuning, docs, demo video, v1.0.

---

## 10. Mission Control UI

Dark mission-control look; monospace telemetry; one colour per subsystem; effects used sparingly.

| Panel | Contents | Ladder |
|---|---|---|
| 3D twin | Spacecraft, sun/orbit direction, thermal colouring, sensor fields of view | MVP |
| Mode / FDIR | Current mode, transition history, active isolations, interlocks, arm state | MVP |
| Telemetry | Measured vs twin vs residual, uncertainty bands, anomaly markers, limits from the dictionary | MVP |
| Thermal map | Heat map + predicted trend with bands; "what if" load sliders | MVP |
| Event timeline | S5 events, telecommands, detections; click to seek replay | MVP |
| Fault lab | Choose fault, target, magnitude, timing; **SIMULATE CATASTROPHIC FAILURE** runs CFS-1 | MVP |
| HIL panel | Source per channel, link health, packet loss, clock offset and sync uncertainty | MVP |
| Incident reports | Autopsies with linked graphs; export Markdown/JSON | MVP |
| VCD viewer | FPGA waveforms from simulation or `logic_probe` | Core |
| Fusion view | Occupancy grid, per-sensor contribution, disagreement, blind spots | Extended |
| Sonar / radar scopes | Range cones, dead zones, ghosts; radar targets as the module reports them | Extended |
| Exploded view | Animated electronics stack | Stretch |

Tech: React + TypeScript + Vite, Three.js on WebGL2 (point clouds as GPU buffers), uPlot for graphs, Zustand for state, WebSocket messages batched per frame.

---

## 11. Tool stack

| Domain | Core | Optional / stretch |
|---|---|---|
| Messaging & data | MQTT (Mosquitto, secured), Protocol Buffers, CCSDS packets, MCAP | Foxglove for viewing, ROS 2 bridge |
| Backend | Python 3.12, FastAPI, NumPy, SciPy | Julia for model fitting |
| Frontend | React, TypeScript, Vite, Three.js (WebGL2), uPlot | WebGPU |
| Thermal | In-house RC network, BDF solver, ensembles/UKF | Elmer FEM (offline check), OpenFOAM |
| Orbit environment | In-house circular orbit + eclipse + fluxes | Basilisk |
| Embedded | ESP-IDF via PlatformIO | — |
| PCB | KiCad, ngspice (heater driver, power path) | — |
| FPGA | Yosys, nextpnr, Verilator, cocotb, GTKWave, SymbiYosys | — |
| Radar | UART parser for the chosen module | GNU Radio with SDR / raw-IF radar |
| LiDAR | Vendor serial driver, NumPy | PCL |
| Quality | pytest, ruff, mypy, Vitest, Playwright, GitHub Actions | — |

---

## 12. Repository layout

```
zvezda/
├── requirements/          # ZV-*.yaml → generated traceability matrix
├── proto/                 # zvezda.proto + CCSDS/PUS definitions + telemetry dictionary
├── core/
│   ├── twin/              # thermal (orbit/lab), power, orbit env, sensor models
│   ├── anomaly/           # whitening, CUSUM/EWMA, correlation
│   ├── fdir/              # mode machine (ground view), FMECA data
│   ├── autopsy/           # signatures, ranking, scoring, report templates
│   ├── fusion/
│   ├── tc/                # PUS-lite services, arm/execute, interlocks
│   ├── record/            # MCAP recorder/replayer
│   └── api/               # FastAPI REST + WebSocket
├── sim/                   # sensor simulators, scenes
├── scenarios/             # YAML: faults, cfs1.yaml, tvac-lite profiles, held-out test set
├── config/                # versioned calibrations and thresholds
├── ui/
├── firmware/              # ESP32 nodes + firmware supervisor
├── fpga/{rtl,tb,golden,formal,boards}/
├── hardware/              # KiCad, ngspice, BOM, mechanical
├── recordings/            # sample MCAP runs for demos and regression
├── docs/                  # architecture, timing, fmeca, modes, fpga-link, safety, ADRs
├── CONTRIBUTING.md  LICENSE  LICENSE-HW  LICENSE-DOCS
├── .devcontainer/
└── docker-compose.yml
```

---

## 13. Metrics (defined precisely)

| Metric | Definition | Target |
|---|---|---|
| **Detection lead time** | `t_limit_cross − t_detect`, where the limit is the operational red limit (e.g. regulator 70 °C). Over **N ≥ 30** injections with random onset, magnitude (including small faults) and initial state | Median ≥ 30 s; report full distribution |
| **Missed detection rate** | Injected faults never detected before limit crossing (or within window for non-limit faults) | < 10 % above the stated detection floor |
| **Detection channel share** | % of detections first raised by power vs thermal vs consistency channels | Reported, no target |
| **False alarm rate** | Alarms per hour on clean runs; **≥ 10 h real HW** plus accelerated SIM | < 1 per hour (HW) |
| **Delay vs false-alarm curve** | Detection delay plotted against false-alarm rate as thresholds sweep | Published in README |
| **Autopsy accuracy** | On held-out test set: top-1, top-3, confusion matrix, calibration | Top-1 ≥ 70 %, top-3 ≥ 90 % |
| **Twin tracking error** | Steady-state |measured − twin| per calibrated node, `lab` mode | ≤ 1.5 °C |
| **Supervisor response** | Limit breach → heater rail off, host disconnected | < 1 s |
| **End-to-end latency** | Sensor sample → pixel; measured by synced timestamp vs `performance.now()` at render, checked once with an LED + camera | < 150 ms (FPGA-wired channels) |
| **UI frame rate** | With 100k LiDAR points displayed, mid-range laptop | ≥ 50 fps |
| **FPGA equivalence** | Replay-injection mode: Python vs Verilator vs FPGA | 100 % bit-exact |
| **Time to first run** | `git clone` → SIM demo | < 5 minutes |

---

## 14. Bill of materials (approximate; buy per stage)

| Stage | Item | Notes |
|---|---|---|
| 2 | ESP32-S3 dev boards ×2–3 | Remote terminals + firmware supervisor |
| 2 | DS18B20 or 10k NTC probes ×6 | Cheap; mount with thermal epoxy/Kapton |
| 2 | INA226 ×2 | Power per load group |
| 2 | Heater/load board parts | Power resistors, logic-level MOSFETs, fuse, **thermal fuse**, heatsink, arm switch |
| 2 | Bench PSU with current limit, electronic load, series resistor | Battery emulation |
| 4 | iCEBreaker (iCE40UP5K) or ULX3S (ECP5) | Open toolchain |
| 5 | HC-SR04 / JSN-SR04T ×3 | Staggered firing |
| 5 | 2D LiDAR (RPLIDAR A1-class) | Class 1 eye-safe |
| Ext. | MLX90640 + emissivity tape | Thermal overlay |
| Ext. | mmWave module (LD2450 suggested) | Choose before writing the simulator |

---

## 15. Safety

- **Heaters:** fused supply, current-limited PSU, a **hardware thermal fuse independent of all software**, the supervisor's limit checks, and a watchdog that switches heaters off if telemetry or the host stops.
- **Arm switch:** no real-hardware fault or heater command runs without a physical arm switch; firmware enforces hard limits.
- **Batteries:** no LiPo on the rig at first; battery is emulated. If added later: protected pack, fire-safe bag, never unattended.
- **LiDAR:** Class 1 eye-safe only.

---

## 16. Risks

| Risk | Likelihood | Mitigation |
|---|---|---|
| Scope explosion | High | Scope ladder; MVP release at Stage 3; stretch items stay stretch |
| Lab twin doesn't match hardware | Medium | Real HW from Stage 2; `lab` environment; calibration with uncertainty |
| False alarms from real-world effects | Medium | Whitening, ARL-based thresholds, emissivity targets, ≥ 10 h HW runs |
| Wi-Fi timing spikes break fusion | Medium | Per-message uncertainty; wired sync pulse; safety-critical paths are wired |
| iCE40 runs out of room | Medium | Utilisation in CI; per-module budget; ECP5 fallback |
| Autopsy looks good only on its own data | Medium | Held-out, compound and unknown-fault test sets |
| Cheap modules poorly documented | Medium | Named module per sensor; recorded sample files; simulator matches real output |
| Heater safety incident | Low | Hardware thermal fuse, arm switch, supervisor, never unattended |

---

## 17. Project governance

- **Licences:** Apache-2.0 (code), CERN-OHL-S or -P (hardware), CC-BY-4.0 (docs).
- **ADRs** (in `docs/adr/`): MQTT vs ZeroMQ, Protobuf, MCAP, CCSDS/PUS-lite, iCE40 vs ECP5, onboard/ground split, RC model vs FEM.
- **Onboarding:** CONTRIBUTING.md, devcontainer, `make sim`, good-first-issues, architecture diagram.
- **Demo script (3 minutes, written in Stage 0):**
  1. Nominal orbit, twin tracking the real rig through TVAC-lite.
  2. Press **SIMULATE CATASTROPHIC FAILURE** (CFS-1).
  3. Early detection fires while the naive limit alarm is still silent.
  4. Supervisor sheds load; mode goes to SAFE automatically.
  5. Autopsy appears; the hidden ground truth is revealed and matches.
  6. Cut to the FPGA waveform: an injected bit flip masked by the TMR voter.

---

## 18. Stretch goals

- ML anomaly detector on residuals, compared on the same held-out set and delay/false-alarm curves.
- Basilisk attitude dynamics with reaction-wheel faults.
- LiDAR tilt-scan 3D with ICP registration.
- Multiple twins (small constellation) with inter-satellite link loss.
- **Incident challenge:** publish MCAP recordings with hidden ground truth for others to diagnose.

---

## 19. Immediate next steps

1. Create the repo layout, licence files and the first ADRs.
2. Write `proto/zvezda.proto`, the CCSDS header code and the starter requirements YAML.
3. docker-compose with a secured Mosquitto, core and ui; CI with the traceability generator.
4. MCAP recorder/replayer with file headers.
5. 3-node thermal RC model with a unit test against the analytical solution.
6. Vertical slice: residual → whitening → CUSUM → S5 event → live graph → identical replay.
7. Write the 3-minute demo script and `scenarios/cfs1.yaml` draft.
8. Order the Stage 2 parts (probes, INA226, heater board parts, ESP32s).
