# ZVEZDA — 3-Minute Demo Script

Source plan: [`docs/plan.md`](plan.md) §17 and [`docs/plan-critique.md`](plan-critique.md) §3 ("Demo story").
Audience: aerospace, embedded, and FPGA engineers. Total runtime: **3:00** (six beats).

---

## Pre-Demo Setup (run before 0:00)

Verify dependencies are installed (`python3 -m pip install -e "core[dev]"` and `cd ui && npm install`), then prepare two terminals and Mission Control in the browser:

1. **Terminal 1 — Launch Mission Control (SIM mode, accelerated warm-up):**

   ```sh
   ZVEZDA_SHORT_WARMUP=1 ZVEZDA_SPEED=10 make sim
   ```

   Wait until `http://localhost:8000` (FastAPI core) and `http://localhost:5173` (Mission Control UI) are up, then open `http://localhost:5173` in the browser. (`Ctrl-C` stops both.)
   *Optional 1x real-time launch:* `make sim`.

2. **Terminal 2 — Ready for headless replay and TVAC-lite commands:**

   > **Timing note:** `make cfs1` runs without `--short-warmup` (`preroll_s = 7260 s`), so pre-run `make cfs1` before presenting to generate `recordings/tmp/cfs1.mcap`; then run `make replay` live in Beat 5.

   ```sh
   # Pre-run before presenting: deterministic CFS-1 recording (runs full preroll_s = 7260 s)
   make cfs1
   # Verify bit-identical replay (ZV-SYS-003) — fast enough to run live in Beat 5
   make replay

   # Optional TVAC-lite orbit-on-bench virtual rig run (config/tvac/leo_default.yaml)
   cd core && python3 -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --source virtual
   ```

3. **FPGA waveform (for Beat 6):** Built into Mission Control's **FPGA & Waveforms** tab ([`VcdViewer`](../ui/src/components/VcdViewer.tsx)), which loads the committed [`recordings/fpga_seu_masking.vcd`](../recordings/fpga_seu_masking.vcd) trace via `GET /api/fpga/vcd` alongside iCE40UP5K utilization. *(GTKWave is optional: `gtkwave recordings/fpga_seu_masking.vcd`.)*

---

## Beat-by-Beat Runbook (0:00 – 3:00)

### Beat 1 (0:00 – 0:35) — Nominal Orbit, Twin Tracking & TVAC-Lite

- **On screen:**
  - Top bar (`ZVEZDA // MISSION CONTROL`): `Mode NOMINAL`, `Sim time T+...`, `Link up`.
  - **3D twin** panel: spacecraft bus rendered with live thermal node colouring and orbital sun vector.
  - **Telemetry** panel: `Measured` vs `Twin` temperature curves tracking inside the shaded **90 % uncertainty band** (`ZV-TH-002`), with the prewhitened `Residual` hugging zero inside `±2σ`.
  - **HIL** panel: channel source provenance (`SIM` / `HW` / `FPGA`), link health, and per-message `sync_uncertainty_us`.
- **Command / optional cut:** If showing the bench thermal-balance story, run or show output from:
  ```sh
  cd core && python3 -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --source virtual
  ```
- **Talking points (with Honest Framing):**
  - *"ZVEZDA is a miniature spacecraft test rig with a live physics twin. The host PC plays the **ground segment** (twin, anomaly engine, autopsy); the FPGA and ESP32s play the **spacecraft**, where all safety-critical protection runs onboard."*
  - *"On a lab bench, heat leaves by natural convection and mount conduction—not radiation to 3 K space. Our twin models both environments explicitly (`spacecraft.yaml` `orbit` vs `lab_rig.yaml` `lab`), and **TVAC-lite** replays the orbit absorbed-flux profile on the physical heater board (`panel_pz`) while the `lab` twin tracks it."*
  - *"For proximity sensing, ultrasonic sonar needs air and would never work in space—it is an honest, cheap lab stand-in alongside hobby-grade LiDAR and radar."*

---

### Beat 2 (0:35 – 0:55) — Triggering CFS-1

- **Action on screen:**
  - In the **Fault lab** panel, click **SIMULATE CATASTROPHIC FAILURE**.
  - In the `Run scenario CFS-1?` confirmation dialog, click **Run CFS-1**.
  - *(Headless equivalent in Terminal 2: `make cfs1`.)*
- **On screen:**
  - `Fault lab` status line updates to `CFS-1 running`.
  - **Event timeline** begins logging `FAULT_INJECTED` markers as [`scenarios/cfs1.yaml`](../scenarios/cfs1.yaml) steps through its compound cascade (`probe_drift` on `payload` at `t+0 s`, `sensor_noise_burst` on `fpga` at `t+60 s`, `parasitic_load` on `bus_5v` at `t+120 s`, `regulator_efficiency_drop` at `t+180 s`, `battery_resistance_rise` at `t+240 s`).
- **Talking points:**
  - *"Instead of a single-fault stunt, **CFS-1** is a replayable cascading failure scenario: sensor drift, a noisy probe cross-checked by the IR array, a parasitic 5 V load, a regulator efficiency drop, and battery internal-resistance heating."*

---

### Beat 3 (0:55 – 1:25) — Early Detection While the Naive 70 °C Alarm Is Silent

- **On screen:**
  - Select `regulator` or `payload` in **Telemetry**; watch `Measured` diverge from the `Twin` 90 % prediction band and `Residual` cross `±2σ`.
  - **Event timeline** raises `PLAUS_*` / `ANOM_CUSUM` / `ANOM_EWMA` detections (amber/red markers on the charts) on `power.bus_5v` and `thermal.*` **tens of seconds before** any node approaches a naive `70 °C` threshold or its configured operational red limit (note that `battery` [`45 °C`] and `payload` [`60 °C`] actually have lower red limits than `70 °C`; `structure`/`radio` = `70 °C`, `regulator` = `100 °C`).
- **Talking points:**
  - *"Notice the naive 70 °C limit alarm is still completely silent. Our anomaly engine detects the departure early using **AR(1)-prewhitened residuals** and **CUSUM/EWMA** tuned to a target in-control average run length (ARL₀)—not naive i.i.d. `nσ` thresholds."*
  - *"Every detection tags **which channel fired first** (power vs thermal vs consistency), so we never credit the thermal twin for a parasitic load that the INA226 power monitor saw directly."*
  - *"Statistically, zero false alarms in one hour only proves `< 3/h` at 95 % confidence; proving `< 1/h` takes `≥ 10 h` clean runs on real hardware with real drift and Wi-Fi gaps."*

---

### Beat 4 (1:25 – 1:55) — Onboard Supervisor Sheds Load & Enters SAFE

- **On screen:**
  - Watch the **Mode and fault protection** strip (`ModeStrip`) at the top: `NOMINAL` → `DEGRADED` (on sensor isolation) → **`SAFE`**, with the reason and timestamp logged in the transition list (`FDIR_OVERCURRENT` / `FDIR_LIMIT_RED`).
  - **Event timeline** logs L2 `FDIR_LOAD_SHED` (`heater_1` and `payload` commanded to `0.0 W`; `bus_5v` clamped to `1.0 W` in `orbit` config, or kept unswitched on `lab_rig` where `switchable: false`).
  - **Telecommand** panel shows leaving `SAFE` requires an explicit ground `MODE_RECOVER` telecommand once breaches clear (and hazardous load commands require two-step **arm → execute**).
- **Talking points:**
  - *"The host did not save the spacecraft—the **onboard supervisor** (`L1/L2`) did. Even if you pull the host cable or crash Mission Control, a `> 5 s` heartbeat timeout (`FDIR_HOST_LOST`, `ZV-FDIR-002`) sends the rig to `SAFE` and cuts heaters within 1 s (`ZV-FDIR-001`), backed on hardware by a physical ARM switch and a 102 °C thermal fuse."*

---

### Beat 5 (1:55 – 2:30) — Machine Autopsy & Deterministic Replay Verification

- **Action on screen:**
  - In **Incident reports**, click the newly created incident to open the Machine Autopsy modal.
  - Show **Measured** (facts with `first to fire` tag and **Show `<channel>`** links that jump **Telemetry** to the incident window), **Timeline**, **Correlation** (*"seen together, not proof"*), and **Hypotheses** (ranked probabilities with `For:` and `Against:` evidence).
  - Click **Reveal** under **Ground truth**: compare the top-ranked hypotheses against the revealed ground truth (`parasitic_load`, `probe_drift`, `regulator_efficiency_drop`, etc.).
- **Command in Terminal 2:**
  ```sh
  make replay
  ```
  Show exit status `0`: `recordings/tmp/cfs1.mcap` replays through a fresh ground pipeline and produces **bit-identical** anomaly events and autopsy reports (`ZV-SYS-003`).
- **Talking points:**
  - *"Machine Autopsy never confuses correlation with proof. Every claim cites telemetry, config SHA-256 hash, and git SHA (`ZV-AUT-001`), keeps an explicit `UNKNOWN` class, and is scored on a separate held-out test set."*
  - *"And `make replay` proves that in deterministic replay of the recorded MCAP stream, every ground event and report reproduces bit-for-bit."*

---

### Beat 6 (2:30 – 3:00) — FPGA Waveform: SEU Bit Flip Masked by TMR Voter

- **On screen:**
  - Switch to Mission Control's **FPGA & Waveforms** (`VcdViewer`) tab (or optionally open [`recordings/fpga_seu_masking.vcd`](../recordings/fpga_seu_masking.vcd) in GTKWave) showing the committed `zvezda_avionics` replay VCD trace:
    - `FAULT_INJECT` (`APID 0x284`) asserts `fi_tmr_a` to flip a bit in redundant state register `tmr_state_a` (and later asserts `fi_dup_b` on the dual-rail CUSUM pipeline, raising `dup_mismatch`).
    - `tmr_mismatch` pulses (`tmr_mismatch_count` in `APID 0x230 HK` increments by `1`) and self-scrubbing restores `tmr_state_a` on the next cycle.
    - `tmr_voted` and the 2-of-3 majority-voted `mode` and `heater_gate` outputs remain completely undisturbed (`ZV-FDIR-003`).
- **Talking points (with Honest Framing & Stage 4 status):**
  - *"A common mistake is claiming CRC catches SEUs—CRC-16 only protects the UART link, so a bit flip inside a pipeline register would still be framed with a valid CRC. Instead, critical supervisor registers use **triple modular redundancy (`tmr_voter`)** and pipeline paths use **duplicate-and-compare (`dup_compare`)**."*
  - *"In **replay-injection mode** (`SET_INJECT_MODE` `0x286` + `INJECT_SAMPLE` `0x283`), the Python golden model, Verilator/Icarus simulation, and FPGA produce bit-identical TM packets (1,056 bytes, 42 packets). Live asynchronous inputs are not expected to be bit-exact."*
  - *(Stage 4 status per [`fpga/STATUS.md`](../fpga/STATUS.md): Stage 4 is complete and verified across Icarus cocotb (`86/86` pass), native Verilator 5.020 (`make -C fpga sim-verilator` byte-exact), SymbiYosys formal proofs (`crc16.sby`, `ccsds_framer.sby`, `plausibility.sby`, `tmr_voter.sby`, `supervisor.sby`), and iCEBreaker synthesis/PnR (`5,235/5,280` LCs / `99.2%`, `9.97 MHz` vs `12.0 MHz` target → ECP5 fallback recommended per [ADR-0005](adr/0005-ice40-start-ecp5-fallback.md); no physical board attached in container and live I²C polling remains a bring-up stub).)*

---

## Quick Reference — Commands & Key Requirements

| Beat | Time | Command / UI Action | Requirement / Metric |
|---|---|---|---|
| Setup | Pre | `ZVEZDA_SHORT_WARMUP=1 ZVEZDA_SPEED=10 make sim` | `ZV-SYS-001` (one-command SIM) |
| 1 | 0:00–0:35 | Observe `3D twin`, `Telemetry`, `HIL` (`make sim` runs `orbit`); optional `python3 -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --source virtual` runs `lab` mode | `ZV-TH-001` (requires calibrated `lab` mode tracking; `tvac --source virtual` only), `ZV-TH-002` (90 % bands) |
| 2 | 0:35–0:55 | **Fault lab** → **SIMULATE CATASTROPHIC FAILURE** → **Run CFS-1** (or `make cfs1`) | Replayable CFS-1 cascade |
| 3 | 0:55–1:25 | Inspect `Residual`, `Event timeline` (`ANOM_CUSUM` / `PLAUS_*`) vs `70 °C` limit | `ZV-DET-001` (median lead ≥ 30 s) |
| 4 | 1:25–1:55 | Observe `ModeStrip` → `SAFE`, `FDIR_LOAD_SHED`, `Telecommand` interlocks | `ZV-FDIR-001`, `ZV-FDIR-002`, `ZV-CMD-001` |
| 5 | 1:55–2:30 | **Incident reports** → **Reveal** ground truth; run `make replay` | `ZV-AUT-001`, `ZV-SYS-003` (bit-exact replay) |
| 6 | 2:30–3:00 | **FPGA & Waveforms** (`VcdViewer`) tab (`recordings/fpga_seu_masking.vcd`; GTKWave optional) | `ZV-FDIR-003` (TMR + formal) |
