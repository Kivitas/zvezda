# ZVEZDA FPGA Utilization & Timing Report (iCEBreaker / iCE40UP5K-SG48)

## Summary

| Metric | Used | Available | Utilization |
|---|---:|---:|---:|
| `ICESTORM_LC` | 5235 | 5280 | 99.2% |
| `SB_LUT4` (Yosys) | 4651 | 5280 | 88.1% |
| `SB_DFF*` | 1724 | 5280 | 32.7% |
| `SB_CARRY` | 0 | — | — |
| `SB_RAM40_4K` | 5 | 30 | 16.7% |
| `SB_MAC16` | 0 | 8 | 0.0% |
| `SB_SPRAM256KA` | 0 | 4 | 0.0% |

## Timing & Safety Checks

- **Target clock:** 12.00 MHz
- **Achieved Fmax:** 9.97 MHz (**FAIL**)
- **TMR preserved FFs (`supervisor.u_tmr_state`):** 48 / 48 (copies A=16, B=16, C=16)
- **DMR preserved FFs (`cusum_a` / `cusum_b`):** A=53, B=53 (OK — symmetric)
- **ADR-0005 threshold:** 70.0% (3696 LCs)
- **ECP5 fallback recommended:** YES — exceeds ADR-0005 ~70% threshold; evaluate ECP5 (ULX3S).

## Per-Module Breakdown (Yosys post-synthesis)

| Module | `SB_LUT4` | `SB_CARRY` | `SB_DFF*` | `SB_RAM40_4K` | `SB_MAC16` |
|---|---:|---:|---:|---:|---:|
| `ccsds_deframer` | 476 | 0 | 134 | 1 | 0 |
| `ccsds_framer` | 251 | 0 | 126 | 2 | 0 |
| `cusum_a` | 160 | 0 | 53 | 0 | 0 |
| `cusum_b` | 198 | 0 | 53 | 0 | 0 |
| `dup_compare` | 38 | 0 | 17 | 0 | 0 |
| `echo_timer` | 88 | 0 | 71 | 0 | 0 |
| `i2c_master` | 77 | 0 | 30 | 0 | 0 |
| `icebreaker_top` | 70 | 0 | 36 | 0 | 0 |
| `logic_probe` | 769 | 0 | 141 | 2 | 0 |
| `plausibility` | 157 | 0 | 54 | 0 | 0 |
| `supervisor` | 1051 | 0 | 310 | 0 | 0 |
| `supervisor.u_tmr_state` | 117 | 0 | 64 | 0 | 0 |
| `sync2_arm` | 8 | 0 | 2 | 0 | 0 |
| `sync_pulse` | 41 | 0 | 22 | 0 | 0 |
| `timestamp_unit` | 103 | 0 | 53 | 0 | 0 |
| `uart_rx` | 57 | 0 | 34 | 0 | 0 |
| `uart_tx` | 22 | 0 | 20 | 0 | 0 |
| `zvezda_avionics_glue` | 968 | 0 | 504 | 0 | 0 |
