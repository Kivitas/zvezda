# ZVEZDA

ZVEZDA is an open-source miniature spacecraft test rig with a live digital twin. It senses its
surroundings (ultrasonic sonar, 2D LiDAR, mmWave radar, thermal IR), measures heat and power, runs
custom Verilog on an FPGA "avionics box", and compares itself against a physics model so it can
**detect faults early, protect itself without help from the host, and explain afterwards what happened.**

![Mission Control, live view](ui/screenshots/live.png)

## Honest framing

- **The sensor suite is a proximity-operations analogue.** Ultrasonic sonar needs air and would not work
  in space; it is a cheap lab stand-in for short-range sensing alongside hobby-grade 2D LiDAR and mmWave
  radar.
- **The rig is in lab air.** In orbit, heat leaves by radiation (`config/thermal/spacecraft.yaml`). On a
  bench, it leaves by natural convection and through the mounts (`config/thermal/lab_rig.yaml`). The twin
  models both explicitly and **TVAC-lite** replays orbit heating profiles on the bench heater board.
- **Ground and onboard are separate.** The host PC plays the *ground segment*. The FPGA and ESP32 boards
  play the *spacecraft*. Anything safety-critical runs onboard, backed in the Stage 2 hardware design
  (not yet physically built) by a physical `ARM` switch, an `80 °C` bimetal gate interlock, and a
  `102 °C` one-shot thermal fuse, so heaters turn off even if the host crashes or loses its link.
- **Deterministic replay-injection vs live hardware.** Bit-exact equivalence between Python golden models,
  Verilator/Icarus simulation, and the FPGA applies strictly in **replay-injection mode**
  (`0x286 SET_INJECT_MODE` + `0x283 INJECT_SAMPLE`). Live asynchronous inputs are not expected to be
  bit-exact.
- **False-alarm statistics.** Zero false alarms in 1 h only bounds the rate at `< 3/h` (95 % confidence,
  rule of three). The `0.100/h` false-alarm rate below is measured on a 10 h clean **SIM** run; real
  `≥ 10 h` hardware clean runs are still pending physical bring-up.

## Status (v1.0 software / simulation / FPGA-sim complete)

All six build stages in [`docs/plan.md`](docs/plan.md) are **complete in software, simulation, and FPGA
simulation/formal verification**:

- **Stage 0–1 (Foundations & Twin):** CCSDS Space Packets, Protobuf envelopes, MCAP recording &
  bit-identical replay (`ZV-SYS-003`), stiff-safe orbit/lab RC thermal & power twin with 90 %
  uncertainty bands (`ZV-TH-002`), AR(1)-prewhitened CUSUM/EWMA detectors, and Machine Autopsy.
- **Stage 2–3 (Firmware, HIL, FDIR & CFS-1):** ESP32-S3 C supervisor (`firmware/lib/zv_supervisor`),
  heater/load board spec, netlist, BOM & ngspice simulation (no KiCad schematic/PCB yet), MQTT/NTP-style
  time-sync ingest, virtual rig emulator, TVAC-lite + calibration pipeline, CFS-1 cascading failure
  scenario, and `35/35` requirements covered in [`docs/traceability.md`](docs/traceability.md).
- **Stage 4 (FPGA Avionics Box):** Verilog-2005 RTL (`fpga/rtl/`), pure-integer golden models, cocotb
  (Icarus 12.0), native Verilator 5.020 replay-injection (`1,056 B / 42 TM packets` byte-exact),
  SymbiYosys formal proofs (`crc16`, `ccsds_framer`, `plausibility`, `tmr_voter`, `supervisor`), and
  iCE40UP5K synthesis/PnR. Per [ADR-0005](docs/adr/0005-ice40-start-ecp5-fallback.md), **ULX3S (ECP5)
  is recommended** for full FPGA + Stage 5 `fusion_vote` deployment (`iCE40UP5K` is at `99.2 %` LCs and
  `9.97 MHz < 12.0 MHz`).
- **Stage 5–6 (Perception Fusion & Mission Control v1.0):** Staggered sonar + 2D LiDAR + LD2450 radar +
  MLX90640 IR occupancy-grid fusion (`NOMINAL <-> DEGRADED`), standalone `fusion_vote.v` +
  `0x287 LIDAR_SECTORS`, Mission Control UI (11 panels across 3 workspace tabs: `Mission Control`,
  `Perception & Fusion`, `FPGA & Waveforms`), and deterministic documentation/config generators
  (`--check` verified in CI).
- **Pending physical hardware:** Physical ESP32-S3 / heater board / FPGA bench bring-up (Stage 2 parts),
  live FPGA I²C sensor decoding (currently a `7'h48` polling stub), and `≥ 10 h` real-hardware clean runs.

## §13 Published Metrics (SIM Evaluation)

Exact numbers reproduced by `make benchmarks` (`python3 -m zvezda.benchmarks --out ../docs/metrics`); see
[`docs/metrics.md`](docs/metrics.md) for full distributions, confusion matrix, and calibration tables.

| Metric | Measured / Evidence | Target (§13) | Status |
|---|---|---|---|
| **Detection lead time** (median, above-floor limit-crossing trials) | **650.7 s** (`n=22`; min `46.7 s`, mean `1049.2 s`, max `3420.7 s`) | `≥ 30 s` | PASS |
| **Missed detection rate** (above stated detection floor) | **0.0 %** (`0/36`; below-floor bracketing `3/6` missed) | `< 10 %` | PASS |
| **Detection channel share** (above floor, target-relevant) | Power `33.3 %` / Thermal `66.7 %` / Other `0.0 %` | Reported | INFO |
| **False alarm rate** (`10 h` clean **SIM**, seed `2027`) | `1` alarm, **0.100/h** (`95 % UB 0.474/h`) | `< 1/h` (HW `≥ 10 h`) | SIM PASS / HW PENDING |
| **Delay vs false-alarm curve** (AMOC threshold sweep) | `120 ch·h` sweep (`h = 2.5..20`, plot below & [`docs/metrics.md`](docs/metrics.md)) | Published in README | PASS |
| **Autopsy accuracy** (held-out, all suites, `n=45`) | **Top-1 86.7 %**, **Top-3 95.6 %** (`single_plant`: `91.7 % / 100.0 %`) | `Top-1 ≥ 70 %`, `Top-3 ≥ 90 %` | PASS |
| **Autopsy calibration** (held-out, `n=45`) | Brier `0.3648`, ECE `0.0271` | Reported | INFO |
| **Twin tracking error** (steady-state `\|measured − twin\|`, `lab` mode) | Virtual rig emulator verified; real physical rig pending | `≤ 1.5 °C` | VIRTUAL RIG ONLY / HW PENDING |
| **Supervisor response** (limit breach → heater rail off, host disconnected) | Verified in Python SIM, virtual rig, C `zv_supervisor`, and FPGA formal/replay (`0.5 s` persist); HW pending | `< 1 s` | SIM/VIRTUAL/FORMAL PASS; HW PENDING |
| **End-to-end latency** (sensor sample → pixel, LED + camera check) | Not yet measured on physical hardware | `< 150 ms` (FPGA-wired) | NOT MEASURED — HW PENDING |
| **UI frame rate** (`100k` LiDAR points, mid-range laptop) | `100k`-point GPU `BufferGeometry` implemented; not benchmarked on target laptop | `≥ 50 fps` | 100k GPU BufferGeometry ready; NOT MEASURED on target laptop |
| **FPGA equivalence** (replay-injection: golden vs Icarus vs Verilator) | **100 % byte-exact** (`1,056 B`, `42 TM packets`) | `100 %` bit-exact | PASS |
| **Time to first run** (`git clone` → SIM demo) | `make sim` / `docker-compose` automated; wall-clock not formally timed | `< 5 min` | NOT FORMALLY TIMED |

> **Statistical caveats ([`docs/metrics.md`](docs/metrics.md)):** Lead time (`t_limit_cross − t_detect`) uses counterfactual red-limit crossings without supervisor load-shedding, and `channel_share` reflects the trial-class allocation (power-visible vs thermal-only faults) across target-relevant channels only. Held-out autopsy Top-1 `86.7 %` (`n=45`) reflects `single_plant` `91.7 %`, `single_synth` `95.2 %`, and `out_of_library` `33.3 %` (`2/6` `UNKNOWN`). Multiclass ECE (`0.0271`) averages across all 10 classes (~85–90 % of pairs sit in `[0.0, 0.1)` negative bins, diluting overall ECE), and normalized single-sum posteriors impose an irreducible Brier floor `≥ 0.5` on dual-fault `compound` incidents.

![Detection Delay vs False Alarm Rate](docs/metrics/delay_far_curve.svg)

## FPGA Avionics Box Utilization (iCE40UP5K-SG48)

Measured from [`fpga/reports/utilization.json`](fpga/reports/utilization.json) (`top.v` on iCEBreaker);
full breakdown in [`fpga/reports/utilization.md`](fpga/reports/utilization.md) and [`fpga/STATUS.md`](fpga/STATUS.md).

| Resource / Check | Used / Measured | Available / Target | Notes |
|---|---|---|---|
| Logic Cells (`ICESTORM_LC`) | **5,235** | 5,280 (**99.2 %**) | `4,651 SB_LUT4` (`88.1 %`) — exceeds `70 %` ADR-0005 threshold |
| Flip-Flops (`SB_DFF*`) | **1,724** | 5,280 (**32.7 %**) | **48 / 48** TMR (`A=16, B=16, C=16`) + **CUSUM DMR `A=53 / B=53`** preserved |
| Block RAM (`SB_RAM40_4K`) | **5** | 30 (**16.7 %**) | `0/8 SB_MAC16`, `0/4 SB_SPRAM256KA` |
| Clock (`Fmax`) | **9.97 MHz** | 12.00 MHz | `timing_met: false` → **ECP5 (ULX3S) fallback recommended** |
| Stage 5 `fusion_vote.v` | `628 SB_LUT4`, `59 FFs`, `231 SB_CARRY` | Standalone (`synth_ice40`) | Verified standalone; held for ULX3S/ECP5 per ADR-0005 |

## Quick start

Requirements: Python 3.12+, Node 22 for the UI, CMake + C11 compiler for firmware host tests, and
Icarus Verilog / Verilator / Yosys / SymbiYosys for FPGA checks. Docker is optional.
Install the core package with `python3 -m pip install -e "core[dev]"` and UI dependencies with
`cd ui && npm install`.

```sh
# Start the core API (http://localhost:8000) and Mission Control UI (http://localhost:5173)
make sim
# Accelerated warm-up launch: ZVEZDA_SHORT_WARMUP=1 ZVEZDA_SPEED=10 make sim

# Headless CFS-1 scenario + bit-identical replay verification (ZV-SYS-003)
make cfs1
make replay

# Python, UI, and firmware host tests
make test         # pytest in core/
make test-ui      # vitest in ui/
make test-fw      # CMake build + ctest for firmware/host

# FPGA verification (Verilog lint, Icarus cocotb + Verilator replay, SymbiYosys formal)
make fpga-lint
make fpga-sim
make fpga-formal

# Quality gates, deterministic generators, and §13 benchmark reproduction
make lint         # ruff check (core and tools)
make check-gen    # verify firmware, FPGA, and telemetry-dictionary generated files are up to date
make trace        # regenerate docs/traceability.md
make benchmarks   # regenerate docs/metrics/*
make all-checks   # run lint, check-gen, check-trace, test, test-ui, build-ui, test-fw, and fpga
```

`make core` and `make ui` start the two servers separately in two terminals if you prefer.

### Environment variables for the core API

Read by `core/zvezda/api/app.py` when the server starts:

| Variable | Meaning |
|---|---|
| `ZVEZDA_AUTOSTART` | Scenario to start on launch. Default `nominal`; set empty to start none. |
| `ZVEZDA_SHORT_WARMUP` | `1` uses a 5-minute detector warm-up instead of the default 2 hours; shorter pre-roll, higher thermal FAR. Default `0`. |
| `ZVEZDA_RECORD` | `0` turns MCAP recording off. Default records each run to `recordings/tmp/<run_id>.mcap`. |
| `ZVEZDA_SPEED` | Initial simulation speed. Default `1` (real time). |
| `ZVEZDA_SOURCE` | `sim` (default), `virtual`, or `hw` (see [`docs/hil.md`](docs/hil.md)). |

To start Mosquitto, the core API, and the UI with Docker, see [`docker-compose.yml`](docker-compose.yml)
and [`deploy/mosquitto/README.md`](deploy/mosquitto/README.md).

## Repository layout

```
requirements/   Requirement IDs (ZV-*) as YAML; source for docs/traceability.md
proto/          Protobuf schema (zvezda.proto) & nanopb options
core/           Python package `zvezda`: twin, anomaly, fdir, fusion, autopsy, tc, fpga, hw, record, api
config/         Versioned calibrations, thermal networks, FDIR rules, autopsy signatures, TVAC profiles
scenarios/      Scenario YAML definitions (cfs1.yaml, held_out/, fault scenarios)
ui/             Mission Control web UI (React, Three.js, WebGL2, uPlot, Zustand)
firmware/       ESP32-S3 remote node firmware + portable C zv_supervisor + host CMake tests
fpga/           Verilog-2005 RTL, pure-integer golden models, cocotb/Verilator TBs, SymbiYosys formal, iCEBreaker top
hardware/       Heater/load board spec, netlist, BOM, ngspice decks, bring-up checklist
recordings/     Sample MCAP runs and FPGA SEU waveform (fpga_seu_masking.vcd)
docs/           Architecture, FPGA link, metrics, FMECA, modes, timing, safety, ADRs, traceability
tools/          Deterministic generators (gen_fw_config.py, gen_fpga_config.py, gen_telemetry_dict.py, traceability.py)
deploy/         Secured Mosquitto broker configuration & ACLs
.github/        CI workflow (.github/workflows/ci.yml)
```

## Documentation

- **System & Architecture:** [docs/architecture.md](docs/architecture.md) · [docs/plan.md](docs/plan.md) · [docs/plan-critique.md](docs/plan-critique.md) · [docs/adr/](docs/adr/) · [CONTRACTS.md](CONTRACTS.md)
- **FPGA & Telemetry Contracts:** [docs/fpga-link.md](docs/fpga-link.md) · [docs/telemetry-dictionary.md](docs/telemetry-dictionary.md) · [fpga/STATUS.md](fpga/STATUS.md) · [fpga/CONTRACTS.md](fpga/CONTRACTS.md) · [fpga/reports/utilization.md](fpga/reports/utilization.md)
- **FDIR, Safety & Timing:** [docs/modes.md](docs/modes.md) · [docs/fmeca.md](docs/fmeca.md) · [docs/timing.md](docs/timing.md) · [docs/safety.md](docs/safety.md)
- **Hardware, HIL & Calibration:** [docs/hil.md](docs/hil.md) · [docs/calibration.md](docs/calibration.md) · [docs/hardware.md](docs/hardware.md)
- **Metrics, Demo & Verification:** [docs/metrics.md](docs/metrics.md) · [docs/demo-script.md](docs/demo-script.md) · [docs/traceability.md](docs/traceability.md) · [CONTRIBUTING.md](CONTRIBUTING.md)

## Licence

- **Software** (`core/`, `ui/`, `tools/`, `deploy/`, `firmware/`, and the rest of the code): Apache License 2.0. See [LICENSE](LICENSE).
- **Hardware designs** (`hardware/`, mechanical, BOM, FPGA board files): CERN-OHL-S-2.0. See [LICENSE-HW](LICENSE-HW).
- **Documentation** (this README, `docs/`, `CONTRIBUTING.md`): CC-BY-4.0. See [LICENSE-DOCS](LICENSE-DOCS).
