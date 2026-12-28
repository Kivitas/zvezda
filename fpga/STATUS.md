# FPGA avionics box: status

Stage 4 (FPGA avionics box) is complete and verified in simulation (Icarus Verilog 12.0 + native Verilator 5.020 C++), formal verification (SymbiYosys + Yosys 0.33 + Z3 4.8.12 / ABC PDR), and iCEBreaker (iCE40UP5K-SG48) synthesis/place-and-route (`yosys` + `nextpnr-ice40` + `icepack`). No physical board is attached to this container.

| Area | RTL | Golden model | Tests (Icarus / Verilator) | Formal |
|---|---|---|---|---|
| Host link: `uart_rx`/`tx`, `sync2`, `crc16`, `ccsds_framer`/`deframer`, `timestamp_unit`, `sync_pulse` | yes | yes | 12/12 Icarus cocotb pass (`test_uart`, `test_crc16`, `test_ccsds`, `test_timebase`) | `crc16.sby` (prove+cover), `ccsds_framer.sby` (prove+4 covers): **PASS** |
| DSP & echo: `fixed_mul_q`, `round_sat`, `median3`, `fir`, `ewma`, `plausibility`, `cusum_detector`, `echo_timer` | yes | yes | 16/16 Icarus cocotb pass (`test_dsp`, `test_echo_timer`) | `plausibility.sby` (prove+bmc+cover): **PASS** (`plausibility`, `cusum_detector`, `echo_timer` wired; `median3`, `fir`, `ewma`, `fixed_mul_q`, `round_sat` standalone-verified only) |
| SEU & TMR: `tmr_voter`, `tmr_reg`, `dup_compare`, `fault_injector` | yes | yes | 7/7 Icarus cocotb pass (`test_seu`) + native Verilator 5.020 smoke pass | `tmr_voter.sby` (prove+cover, ZV-FDIR-003): **PASS** |
| Supervisor (`supervisor.v`) + config/code generator (`tools/gen_fpga_config.py`) | yes | yes | 3/3 Icarus cocotb pass (`test_supervisor`) + 7/7 config gen tests pass | `supervisor.sby` (`abc pdr` prove + 5 covers: F1, F2, F3, ZV-FDIR-003): **PASS** |
| Peripherals: `i2c_master`, `logic_probe` | yes | yes | 2/2 Icarus cocotb pass (`test_i2c`, `test_logic_probe`) | — (`i2c_master` live polling is a bring-up stub in `zvezda_avionics.v`) |
| Integration: `zvezda_avionics`, iCEBreaker `top.v` + `.pcf`, `fpga/Makefile`, `utilization_report.py`, ground decoder (`core/zvezda/fpga/`) | yes | yes | `make -C fpga sim` (82/82 Icarus pass) + `make -C fpga sim-verilator` (**1056 B, 42 TM pkts byte-exact** vs golden & Icarus) + 40/40 ground tests pass | — |
| Stage 5 fusion: `fusion_vote.v` + TC `0x287 LIDAR_SECTORS` (standalone per ADR-0005) | yes (not in iCE40 top) | yes (`golden/fusion_vote.py`) | 22/22 Stage 5 tests pass (`test_fusion_vote.py`: 3 cocotb pytest runners [default/custom/4-sector] + `core/tests/test_sensors_sim.py`: 8 tests + `core/tests/test_fusion.py`: 11 tests; standalone synth `628 SB_LUT4`, `59 FFs`, `231 SB_CARRY`) | — (`verilator --lint-only -Wall` clean) |

## Key Verification & Resource Highlights
- **Lint (`make -C fpga lint`):** `verilator --lint-only -Wall` exits `0` with zero warnings across `zvezda_avionics.v` (and submodules) plus standalone `fusion_vote.v`.
- **Bit-exact replay-injection:** 19-TC replay scenario (`SET_INJECT_MODE`, `HEARTBEAT`, `PROBE_ARM`, `SET_LOAD`, nominal telemetry, `FAULT_INJECT` on TMR & dup_compare, bad-CRC drop, red-limit breach → `SAFE`) produces **100% byte-identical CCSDS TM output** (1,056 bytes, 42 packets) across `golden.avionics`, Icarus Verilog 12.0, and Verilator 5.020.
- **Note on cocotb + Verilator 5.020:** All `cocotb 2.x` releases (`2.0.0`–`2.1.0`) call `VerilatedVpi::clearEvalNeeded` / `doInertialPuts` / `evalNeeded`, absent in Ubuntu 24.04's Verilator 5.020. Per-module cocotb runs use Icarus 12.0 (`SIM=icarus`); Verilator 5.020 is verified via the native C++ replay harness (`fpga/tb/verilator_replay_tb.cpp`, target `make -C fpga sim-verilator`).
- **Scope & current bring-up limitations:**
  - Live I²C sensor polling is currently a bring-up stub in `zvezda_avionics.v` (polls `7'h48` and discards response); live heater cutoff currently relies on the heartbeat watchdog, while onboard thermal/power fault sensing is verified in replay-injection mode (`TC 0x286` / `0x283`).
  - Unintegrated DSP modules (`median3`, `fir`, `ewma`, `fixed_mul_q`, `round_sat`) are standalone-verified in cocotb/golden tests and are not yet wired into `zvezda_avionics.v`.
  - Single-channel plausibility: `u_plaus` in `zvezda_avionics.v` is currently single-channel; multi-node banked plausibility is queued for the ECP5 target per [ADR-0005](../docs/adr/0005-ice40-start-ecp5-fallback.md).
- **iCEBreaker (iCE40UP5K-SG48) Utilization (`fpga/reports/utilization.json`):**
  - Logic cells: **5,235 / 5,280 (99.2%)** (`4,651 SB_LUT4`, `1,724 FFs`, `5/30 SB_RAM40_4K`, `0/8 SB_MAC16`, `0/4 SB_SPRAM256KA`)
  - Timing: **Fmax = 9.97 MHz** vs `12.0 MHz` target (`timing_met: false`; default `pnr` enforces timing, `ALLOW_TIMING_FAIL=1` used only for ADR-0005 exploration)
  - Hardware defaults: `FAULT_INJECT_EN=0` on `boards/icebreaker/top.v`, `HB_TIMEOUT_TICKS=11` (`(5.0 s, 5.5 s]` watchdog guarantee with free-running 500 ms divider), 12-bit POR counter (`~341 µs`), 200 ms LED pulse stretcher for SEU mismatches
  - TMR preservation: **48 / 48** triplicated supervisor state FFs preserved (`A=16, B=16, C=16`)
  - DMR preservation ([`utilization_report.py`](tools/utilization_report.py)): **`cusum_a=53 / cusum_b=53`** (`cusum_dmr_symmetric: true`, zero merging warnings) confirming both dual-rail CUSUM lanes are preserved identically.
  - **ADR-0005 status:** `99.2%` LCs (`> 70%` / `3,696 LC` threshold), `9.97 MHz < 12.0 MHz` target → **ECP5 fallback recommended** (`ecp5_fallback_recommended: true`; move to ULX3S / ECP5 when deploying full avionics with Stage 5 `fusion_vote.v`, TC `0x287 LIDAR_SECTORS`, and banked multi-node `plausibility`).
  - **Stage 5 `fusion_vote.v` (standalone per ADR-0005):** Not instantiated in `zvezda_avionics.v` iCE40UP5K build. Standalone `yosys synth_ice40 -top fusion_vote` reports `628 SB_LUT4`, `59 FFs` (`7 SB_DFFESR + 51 SB_DFFESS + 1 SB_DFFSR`), `231 SB_CARRY`. Pairs with host-to-FPGA TC `0x287 LIDAR_SECTORS` (`left_mm, front_mm, right_mm, valid_mask`; `0xFFFF` = invalid sector).
- **SEU waveform:** `recordings/fpga_seu_masking.vcd` records injected `fi_tmr_a` masking and `dup_mismatch` detection.
- **Traceability:** `ZV-FDIR-003` covers the 16-bit `supervisor.u_tmr_state` register (plus `cusum` `dup_compare`) → **35/35** requirements covered in `docs/traceability.md`.

Contract: [CONTRACTS.md](CONTRACTS.md). Utilization report: [reports/utilization.md](reports/utilization.md).
