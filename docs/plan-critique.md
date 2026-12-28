> Independent critique of **plan v1**, written by a reviewer agent before plan v2 (`docs/plan.md`).
> Section numbers (§N) refer to plan v1. Plan v2 §0 lists each problem below next to the fix it received.

# ZVEZDA plan critique

I read /home/user/plan.md and did not edit it. Section numbers are given as §N.

## 1. Top 10 problems, ranked

**1. The thermal twin models a spacecraft, but the rig sits in lab air (§4 M1.4, Stage 3).** On a bench, convection (h ≈ 5–10 W/m²K) and conduction into the mounts dominate. Radiation to space (σεA(T⁴−T_env⁴)) is close to zero. So HIL residuals will be large and the calibration of C and G will soak up modelling error. *Fix:* keep two explicit models: `env=orbit` (SIM) and `env=lab` (convective sink at room temperature, which HIL uses). Better still, run the orbit model as an **environment emulator** that drives the heater board to reproduce eclipse and sun heating ("TVAC-lite"). This is how real thermal balance tests work, and it ties SIM and HW into one story.

**2. There is no real FDIR or mode architecture.** Safe mode is a single sentence in CFS-1 (§4 Stage 2), and every detection and response runs in host Python, which is effectively the ground segment. *Fix:* add §4.x "FDIR & Modes":
- Modes: BOOT → NOMINAL → DEGRADED → SAFE → SURVIVAL, with guarded transitions.
- FDIR levels:
  - L0: in the unit (the FPGA plausibility check sets a flag).
  - L1: the subsystem isolates the sensor.
  - L2: the onboard supervisor sheds load.
  - L3: ground (core) diagnosis and autopsy.
- An FMECA-lite table mapping each fault, its detection, its isolation and its recovery.
- The FPGA or ESP32 acts as the onboard supervisor, so heater cutoff and load shedding still work when the host is dead.

**3. The metrics are undefined or easy to game (§9).**
- "Lead time vs fixed threshold" depends entirely on where the threshold sits.
- "≥30 s median" from how many trials, and over what spread of fault magnitudes?
- For a parasitic load, most of the lead time comes from the power monitor seeing it immediately. That is a different sensor, not the twin's prediction.

*Fix:*
- Set the naive alarm to the operational limit (for example the regulator's 70 °C red limit).
- Define lead time = t_limit_cross − t_detect, over N ≥ 30 injections with random onset, magnitude (including small faults) and initial state.
- Report the distribution, the missed-detection rate and the share of detections that came from the power channel versus the thermal channel.
- Publish a detection-delay vs false-alarm-rate curve (the AMOC/ROC trade-off), not one number.

**4. The false-alarm statistics don't hold up (§4 Stage 2, §8, §9).**
- One clean hour with zero alarms only bounds the rate at < 3/h (95%, rule of three). Showing < 1/h needs about 3 h with zero alarms, and about 10 h for a stable estimate.
- SIM noise comes from your own white Gaussian model, so the SIM false-alarm rate is fixed by construction.
- Residuals are autocorrelated, so CUSUM thresholds based on i.i.d. σ are wrong. The "6.1σ" in the report is overstated for the same reason.

*Fix:* set CUSUM h and k from the target ARL₀ (average run length before a false alarm) using whitened residuals (AR(1) prewhitening, or use innovation sequences). Accelerate long SIM runs. Most importantly, quote the false-alarm rate on **real hardware** clean runs of ≥ 10 h, because real data has drift, emissivity effects and Wi-Fi gaps.

**5. Autopsy scoring is circular (§4 Stage 2, §9 "≥80% top-1").** One author writes both the fault library and the rule base mapping signatures to causes, so 80% is close to a tautology. *Fix:*
- Use a confusion matrix over a held-out test set: compound faults (two at once), magnitudes near the detection floor, and faults outside the library that should be scored as `UNKNOWN`.
- Add top-3 accuracy and a calibration check on the ranking scores.
- Define the ranking method itself (for example a weighted signature-match score, or naive-Bayes over signature features).

**6. The time-sync claims are false precision (§2 "One clock… µs").** SNTP over ESP32 Wi-Fi gives roughly 1–10 ms offset, with asymmetric latency and 50–200 ms spikes. *Fix:*
- Every message carries `t_sample_device`, `t_host_rx`, `t_aligned` and `sync_uncertainty_us`.
- Write a sync budget: 10 ms at 1 m/s is 1 cm, which is fine for this rig.
- Estimate offset NTP-style (min-RTT filter) and drift by linear regression.
- Stretch: a wired sync pulse (PPS-style GPIO) from the FPGA to every node gives µs alignment, cheaply.

**7. The FPGA's role is unclear and the data paths contradict each other (§2, Stage 3 item 4, §4 Stage 4).**
- The ESP32 → FPGA → host chain is ambiguous.
- The LiDAR connects to the host or a node, so `fusion_vote` on the FPGA has no LiDAR input.
- The SEU fault is "caught by CRC", but CRC only protects the link. A flipped pipeline register is framed with a *valid* CRC.

*Fix:* make the FPGA the "avionics box":
- It times the ultrasonic echoes directly (µs capture, the ideal FPGA job), reads probes and power monitors, timestamps, and runs plausibility and CUSUM checks.
- ESP32s become remote terminals over Wi-Fi.
- Either drop the LiDAR from `fusion_vote` or feed it sector minimum ranges from the host.
- Detect SEUs with TMR on selected registers plus parity or duplicate-and-compare, and show the injected flip being masked.

**8. The vertical slice is the wrong one (§4 M1.1, §14).** Sonar is the least space-relevant sensor, and the central story is thermal/power anomaly detection. *Fix:* make the slice simulated 3-node RC model → residual → CUSUM → `Event` → live graph with an anomaly marker → replay. Pull the cheap hardware (DS18B20/NTC, INA226, heater board) into week 4–6, not week 10. Real data early is the best defence against problem 1.

**9. Determinism and replay are asserted, not designed (§2, §3).**
- An asyncio pipeline driven by wall-clock time won't replay bit-exactly.
- `kind = REPLAY` overwrites provenance, so a replayed HW run no longer says it was HW.
- There is no schema versioning.

*Fix:*
- Drive all models by message time, never wall time, with seeded RNGs.
- Make the anomaly, fusion and autopsy stages pure functions of the ordered input stream.
- Keep `kind` as the original source and add a separate `replayed` flag.
- Give each recording a header with proto schema hash, git SHA, config hash and scenario seed.
- Record in **MCAP**, which gives Foxglove compatibility for free.
- Follow proto evolution rules (never reuse field numbers) and add a CI test that old recordings still decode.

**10. The schedule isn't realistic (§4, 22 weeks).** Stage 1 alone (3D model, 4 sensor simulators, thermal/power/orbit, occupancy grid plus Kalman tracker) is about 3 months part-time. *Fix:* re-baseline to roughly 9–12 months with a scope ladder. MVP = thermal/power twin + heater HW + anomaly + autopsy + CFS-1. Detail in §4 below.

## 2. Technical errors and questionable claims

- **Sonar in space (§1, CFS-1).** Ultrasound needs a medium, and an aerospace reviewer will flag it immediately. Frame the sensor suite as a "proximity-ops analog" and state that sonar is a lab stand-in.
- **IR camera vs probe (§4 report).** A 4.8 °C disagreement between the IR array and probe 3 is *normal* for the MLX90640: ±1.5 °C accuracy, plus emissivity errors on shiny parts and solder. Use emissivity tape or Kapton dots and per-pixel emissivity, or this rule will false-alarm constantly.
- **mmWave modules (§4 M1.3, Stage 3 item 5).** Cheap 24 GHz parts (LD2410) give presence plus distance gates, with no angle or velocity per target. The LD2450 gives 3 targets with x, y and speed. Only TI IWR-class modules give point clouds. Name the module and make the simulator match its output.
- **HC-SR04 / JSN-SR04T.** Several units fired together cross-talk, so stagger the firing. The JSN-SR04T has a minimum range of about 20–25 cm and a wide cone. Ultrasonic multipath "ghosts" are real; model ring-down too.
- **MLX90640 rate.** Realistic refresh is about 4–8 Hz at 1 MHz I²C. Its calibration maths is floating-point heavy, so keep it on the ESP32 or host, not the FPGA.
- **LiDAR 3D via tilt (§1, §9).** A tilted 2D LiDAR builds a 3D scan in seconds, not live. "≥50 fps with full point cloud" needs a stated point count (for example 100k–500k points). WebGPU (§5) is unnecessary; WebGL2 point buffers are enough.
- **Latency < 150 ms (§9).** Name the measurement method, for example an LED toggle filmed by camera, or a synced timestamp compared with `performance.now()` at render. MQTT through Python to a WebSocket fits comfortably if the Wi-Fi hop is budgeted.
- **iCE40UP5K resources** (5.3k LUTs, 8 DSP blocks, 30 EBR, 1 Mbit SPRAM, realistically 24–48 MHz). The module list fits if modest: the FIR uses the DSP blocks and `logic_probe` uses SPRAM. A full I²C master, several UARTs, CRC, CUSUM and the probe together may be about 60–80% full. Put a utilization report in CI and set a budget per module.
- **"Bit-exact on the real FPGA" (§4 Stage 4 exit).** This is only possible in a replay-injection mode, where a recorded stream goes in over UART on a deterministic schedule and the outputs are captured. Live async inputs won't be bit-exact. Say so.
- **Report example.** σ ≈ 2 °C on a model residual means the twin is loose; quote the source of σ (model plus sensor). "Root cause NOT CONFIRMED" alongside a "correctly ranked" exit criterion is fine, but define what "correct" means.
- **RC solver.** The network is stiff (small regulator C next to a large structure C) and has a T⁴ term. Use an implicit or BDF solver, or a matrix exponential for the linear part.
- **60-minute prediction (§4 M1.4).** This needs uncertainty bands, via a parameter ensemble or a UKF on C and G. Otherwise it is false confidence.
- **Battery faults on a bench PSU (§11).** These are SIM-only unless you emulate them with a series resistor and an electronic load. State that.

## 3. Missing pieces

- **Requirements.** Give requirements IDs (ZV-SYS-0xx, ZV-FDIR-0xx), each with a verification method (test, analysis, inspection or demo) and a test ID. Generate the traceability matrix in CI.
- **TM/TC conventions.** Replace the custom FPGA frame (§3) with a **CCSDS Space Packet** header (APID, sequence flags, 14-bit count) plus CRC. On the host, add **PUS-lite** services:
  - S1: telecommand acceptance and execution acknowledgement.
  - S3: housekeeping.
  - S5: event reports.
  - S12: parameter monitoring, which *is* your plausibility layer.
  - S19: event-action, which *is* safe mode.

  This costs almost nothing and maps directly onto the existing design.
- **Command safety.** MQTT commands can switch heaters. Add command verification, interlocks (arm state, temperature limits), and two-step "arm/fire" for hazardous telecommands. Mosquitto must not stay at its default anonymous access: bind to localhost or the LAN, use per-node credentials and topic ACLs, and offer TLS as an option.
- **Configuration management.** Version parameters such as thermal C and G, thresholds and calibration. Every report should cite the config hash used.
- **Telemetry dictionary.** Generate it from the proto: units, limits, APIDs.
- **ADRs.** List the initial set: MQTT vs ZeroMQ, Protobuf, MCAP, iCE40 vs ECP5, the onboard/ground split.
- **Licensing.** Apache-2.0 for code, CERN-OHL-P/S for hardware, CC-BY-4.0 for docs.
- **Onboarding.** CONTRIBUTING, a devcontainer, `make sim`, good-first-issues, and an architecture diagram in docs.
- **Demo story.** Write a 3-minute video script before building (§14 item 6 is close to this). Suggested arc: nominal orbit → injected fault → early detection while the naive alarm is still silent → automatic safe mode → autopsy with the ground truth revealed.

## 4. Scope and schedule

Cut or move to stretch:
- Radar (simulator and hardware), the LiDAR tilt/3D mode, exploded view, WebGPU, Elmer FEM, the live `logic_probe` stream (keep VCD viewing), "Verilator-in-the-loop in the UI", and the Kalman tracker (keep the occupancy grid).

Reorder:
1. Thermal/power vertical slice in SIM.
2. Heater board + INA226 + probes in real hardware, calibrated against the model.
3. Anomaly engine + autopsy + CFS-1 on both SIM and HW.
4. FPGA as sonar-timing and supervisor front end.
5. Fusion and 3D polish.

The FPGA stage is the strongest differentiator, so give it room and don't squeeze it into 5 weeks at the end.

## 5. Cheap ways to impress aerospace/FPGA engineers

- CCSDS packets plus PUS-lite services, as in §3 above.
- A mode state machine diagram and an FMECA table in the docs.
- An FPGA hardware supervisor: watchdog plus thermal limit that cuts heater power independently of host and ESP32. This is real FDIR level 1/2.
- A TMR voter with SEU injection, shown masking the fault in the waveform.
- SymbiYosys proofs on the CRC, frame encoder and voter; small effort, high signal.
- A wired sync pulse, with its offset measured and plotted.
- Detection-delay vs false-alarm curves in the README instead of single numbers.
- TVAC-lite: the orbit profile reproduced on the heater board, with the twin tracking it.
- MCAP recordings that open in Foxglove.
- A requirements traceability matrix generated by CI.
- Resource and timing reports per commit, plotted over time.
- The "incident challenge" (§13): publish recordings with hidden ground truth. It is cheap and makes a good community hook.
