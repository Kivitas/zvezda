# ZVEZDA System Architecture (`docs/architecture.md`)

Sources: [`docs/plan.md`](plan.md) §3–§5, [`CONTRACTS.md`](../CONTRACTS.md), [`fpga/CONTRACTS.md`](../fpga/CONTRACTS.md), and [`docs/adr/0006-onboard-ground-split.md`](adr/0006-onboard-ground-split.md).

## Honest Framing

- **Proximity-ops analogue:** Ultrasonic sonar requires air and is a bench stand-in for short-range sensing alongside hobby-grade 2D LiDAR and mmWave radar.
- **Lab air vs orbit:** On the bench, heat leaves by natural convection and mount conduction (`config/thermal/lab_rig.yaml`) rather than radiation to 3 K space (`config/thermal/spacecraft.yaml`). **TVAC-lite** replays the orbit absorbed-flux profile onto the physical heater plate while the `lab` twin tracks it.
- **Spacecraft vs ground split:** The host PC plays the **ground segment**; the FPGA avionics box and ESP32-S3 nodes play the **spacecraft**. All safety-critical protection (limit cutoff, watchdog, load-shedding, hardware interlocks) runs onboard so heaters turn off even if the host crashes or disconnects. The Stage 2 heater/load board is designed and ngspice-simulated, not yet physically built.
- **Live `7'h48` I²C polling stub:** `i2c_master.v` in `zvezda_avionics.v` currently polls address `7'h48` on `hk_tick_live` and discards the returned bytes; live sensor decoding into `supervisor.v` is not yet wired, so live heater cutoff currently relies on the `HEARTBEAT` watchdog (`> 5 s`).
- **Standalone `fusion_vote.v` & ADR-0005:** Per [`docs/adr/0005-ice40-start-ecp5-fallback.md`](adr/0005-ice40-start-ecp5-fallback.md), `iCE40UP5K` is at `97.0 %` LCs (`5,121 / 5,280`) and `10.60 MHz < 12.0 MHz`, so Stage 5 `fusion_vote.v` and `0x287 LIDAR_SECTORS` remain standalone (verified in cocotb/synthesis) for the ULX3S/ECP5 migration; similarly, Python `FusionStage` runs standalone behind `/api/fusion` rather than feeding `IncidentCorrelator`/`Autopsy`.
- **Replay-injection-only bit-exactness:** Byte-identical TM equivalence across the Python golden model, Icarus Verilog, and Verilator applies strictly in deterministic replay-injection mode (`0x286 SET_INJECT_MODE` + `0x283 INJECT_SAMPLE`); live asynchronous inputs are not expected to be bit-exact.
- **Pending `≥ 10 h` real HW clean run:** Physical bench bring-up and `≥ 10 h` clean hardware false-alarm runs are pending (0 alarms in 1 h only bounds the false-alarm rate at `< 3/h` at 95 % confidence).

## Segment Architecture

```mermaid
flowchart LR
    subgraph SPACE["Space Segment (The Rig)"]
        ESP["ESP32-S3 Terminals (Wi-Fi MQTT, DS18B20, INA226, C Supervisor)"]
        FPGA["FPGA Avionics Box (Echo Timer, Plausibility, CUSUM, TMR Supervisor)"]
        HW["Heater and Load Board (80 C Bimetal, 102 C Fuse TF1, AO3400A)"]
        ARM["Physical ARM Switch"]
        SONAR["Ultrasonic Sonar (JSN-SR04T/HC-SR04)"]
        RADAR["mmWave Radar (HLK-LD2450) / MLX90640 IR"]
        LIDAR["2D LiDAR (RPLIDAR A1-class)"]
        FPGA -->|PPS Wired Sync Pulse| ESP
        FPGA -->|PWM and Heater Gate| HW
        ESP -->|PWM and Heater Enable| HW
        ARM -->|Hardware AND| HW
        SONAR -->|Echo pulse| FPGA
        RADAR -->|UART / I2C| ESP
    end

    subgraph GROUND["Ground Segment (Python core/zvezda)"]
        INGEST["Ingest (FPGA UART Decoder + MQTT Ingest)"]
        TSYNC["Time Alignment (NTP-style Min-RTT + Regression)"]
        TWIN["Digital Twin (Orbit / Lab RC Network + Power)"]
        ANOM["Anomaly Engine (L0 Plausibility + AR1 Whitener + CUSUM/EWMA)"]
        AUTOPSY["Correlator and Machine Autopsy (Naive-Bayes + Evidence)"]
        TC["TC Service (PUS-lite S1, Arm-Execute, Interlocks)"]
        REC["MCAP Recorder and Deterministic Replayer"]
        FUSION["Standalone Perception Fusion (/api/fusion, 2D Grid + Sonar FDIR)"]
        API["FastAPI REST and WebSocket Server"]
        INGEST --> TSYNC --> TWIN --> ANOM --> AUTOPSY --> API
        TSYNC --> REC
        ANOM --> REC
        AUTOPSY --> REC
        TC --> INGEST
        API --> TC
        FUSION <--> API
    end

    subgraph UI["Mission Control UI (React + Three.js + WebGL2 + uPlot)"]
        WS1["Tab 1: Mission Control (3D Twin, Telemetry, Forecast, Fault Lab, Timeline, Incidents, TC, HIL)"]
        WS2["Tab 2: Perception and Fusion (Fusion View, Sonar and Radar Scopes)"]
        WS3["Tab 3: FPGA and Waveforms (VCD Logic-Probe Viewer)"]
    end

    LIDAR -->|USB| GROUND
    GROUND -.->|"0x287 LIDAR_SECTORS (ECP5 per ADR-0005)"| FPGA
    FPGA <-->|"UART 115200 8N1 CCSDS 0x210-0x287"| INGEST
    ESP <-->|"Mosquitto MQTT CCSDS + Protobuf"| INGEST
    API <-->|"HTTP REST + WS /ws/telemetry"| WS1
    API <-->|"GET /api/fusion, POST /api/fusion/fault"| WS2
    API <-->|"GET /api/fpga/vcd, /api/fpga/utilization"| WS3
```

### 1. Space Segment (Onboard)

- **ESP32-S3 remote terminals** ([`firmware/`](../firmware/README.md)): Sample DS18B20 1-Wire probes, INA226 power monitors, and optional MLX90640 / mmWave radar (`HLK-LD2450`) peripherals; run the C port of the supervisor (`zv_supervisor`), drive heater PWM/enable, and communicate via CCSDS Space Packets + Protobuf over secured Mosquitto MQTT (`deploy/mosquitto/`).
- **FPGA avionics box** ([`fpga/`](../fpga/STATUS.md), [`docs/fpga-link.md`](fpga-link.md)): Captures microsecond ultrasonic echo timing (`echo_timer` from `JSN-SR04T`/`HC-SR04`), stamps telemetry (`timestamp_unit`), emits a wired PPS-style `sync_pulse` to ESP32s, runs L0 plausibility + dual-rail `dup_compare` CUSUM + 2-of-3 TMR `supervisor`, captures `logic_probe` waveforms, and exchanges fixed-layout CCSDS packets over UART `115200 8N1`. Stage 5 `fusion_vote.v` and host → FPGA `0x287 LIDAR_SECTORS` are verified standalone per ADR-0005 for the ULX3S/ECP5 migration.
- **Heater & load board** ([`docs/hardware.md`](hardware.md)): Stage 2 design (not yet physically built) enforcing hardware-only last-resort safety with an `80 °C` bimetal gate interlock, a `102 °C` one-shot series thermal fuse (`TF1`), and a physical `ARM` switch ANDed in hardware with the heater MOSFET gate.

### 2. Ground Segment (`core/zvezda/`)

- **Ingest & time alignment:** [`core/zvezda/fpga/`](../core/zvezda/fpga/ingest.py) (UART CCSDS decoder), [`core/zvezda/hw/`](../core/zvezda/hw/ingest.py) (MQTT + `timesync.py` NTP-style min-RTT offset/drift regression), and host-USB 2D LiDAR (`RPLIDAR A1`-class) drivers normalize SIM, virtual rig, HW, and FPGA sources into `Envelope` streams driven strictly by message time `t_us` (never wall clock).
- **Digital twin (`twin/`):** Stiff-safe implicit BDF RC thermal network (`orbit` radiative vs `lab` convective/conductive) with 90 % parameter-ensemble uncertainty bands (`ZV-TH-002`) plus bus/regulator/battery power model.
- **Anomaly & correlation (`anomaly/`):** L0 plausibility (`range`, `rate`, `stuck`, `seq_gap`), AR(1) residual prewhitening + periodic baseline removal, ARL₀-calibrated CUSUM/EWMA detectors, and graph-based `IncidentCorrelator`.
- **Perception fusion (`fusion/`):** Standalone `FusionStage` served behind `/api/fusion` and `/api/fusion/fault` (not wired into `TSYNC` → `Autopsy`); integrates 3× JSN-SR04T ultrasonic sonar, RPLIDAR A1-class 2D LiDAR, LD2450 radar, and MLX90640 IR into a 2D log-odds occupancy grid with disagreement heatmaps, blind spots, and L0/L1 sonar stuck-at isolation (`NOMINAL <-> DEGRADED`).
- **Machine autopsy (`autopsy/`):** Naive-Bayes diagnostic engine over `config/autopsy/signatures.yaml` with explicit `UNKNOWN` class, calibrated posteriors, and evidence citations (`config` SHA-256, `git` SHA, telemetry links).
- **TC service (`tc/`) & MCAP recording (`record/`):** PUS-lite S1 telecommands with 10 s two-step `arm -> execute` and interlock enforcement (`ZV-CMD-001`), plus deterministic MCAP recording and replay (`ZV-SYS-003`).
- **FastAPI (`api/`):** Serves REST endpoints (`/api/health`, `/api/model`, `/api/scenarios`, `/api/tc`, `/api/incidents`, `/api/forecast`, `/api/fusion`, `/api/fusion/fault`, `/api/fpga/vcd`, `/api/fpga/utilization`, etc.) and batched `/ws/telemetry` WebSocket frames.

### 3. Mission Control UI (`ui/`)

Built with React 18, TypeScript, Vite, Three.js (`WebGL2`), `uPlot`, and Zustand across **3 workspace tabs** (`Mission Control`, `Perception & Fusion`, `FPGA & Waveforms`) and **11 panels**:

1. **Tab 1 — `Mission Control` (3-column ops grid + Header & ModeStrip):**
   - `ForecastPanel` (15-min thermal trend map & 90 % uncertainty bands)
   - `FaultLab` (fault injection, scenario runner, what-if load sliders, & **SIMULATE CATASTROPHIC FAILURE** CFS-1 trigger)
   - `Twin3D` (live 3D spacecraft thermal colouring & orbit sun vector)
   - `TimelinePanel` (S5 events, detections, telecommands)
   - `IncidentsPanel` (Machine Autopsy reports & ground-truth reveal)
   - `TelemetryPanel` (measured vs twin vs residual charts)
   - `TelecommandPanel` (two-step arm/execute & mode recovery)
   - `HilPanel` (channel source provenance, link health, sync uncertainty)
2. **Tab 2 — `Perception & Fusion`:**
   - `FusionView` (2D occupancy grid, per-sensor layers, disagreement & blind spots via `GET /api/fusion` and `POST /api/fusion/fault`)
   - `SensorScopes` (sonar cones, LiDAR sweep, LD2450 radar targets)
3. **Tab 3 — `FPGA & Waveforms`:**
   - `VcdViewer` (interactive VCD waveform & utilization viewer for `recordings/fpga_seu_masking.vcd` and `0x270 PROBE` dumps via `GET /api/fpga/vcd` and `GET /api/fpga/utilization`)

## Modes & FDIR Summary

- **Mode machine** ([`docs/modes.md`](modes.md)): `BOOT` → `NOMINAL` (self-test pass) or `SURVIVAL` (self-test fail / critical temp); `NOMINAL` ↔ `DEGRADED` (L1 sensor isolation / recovery); `NOMINAL`/`DEGRADED` → `SAFE` (red limit `0.5 s`, overcurrent `2.0 s`, host lost `> 5 s`, blind safe node); `SAFE` → `SURVIVAL` (critical temp); recovery to `NOMINAL` requires ground `MODE_RECOVER` with zero active breaches.
- **Cross-references:** [`docs/modes.md`](modes.md) · [`docs/timing.md`](timing.md) · [`docs/safety.md`](safety.md) · [`docs/fpga-link.md`](fpga-link.md) · [`docs/fmeca.md`](fmeca.md) · [`docs/hil.md`](hil.md) · [`docs/calibration.md`](calibration.md).
