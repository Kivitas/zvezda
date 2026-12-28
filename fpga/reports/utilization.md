# ZVEZDA FPGA Utilization & Timing Report (iCEBreaker / iCE40UP5K-SG48)

## Summary

| Metric | Used | Available | Utilization |
|---|---:|---:|---:|
| `ICESTORM_LC` | 5121 | 5280 | 97.0% |
| `SB_LUT4` (Yosys) | 4537 | 5280 | 85.9% |
| `SB_DFF*` | 1701 | 5280 | 32.2% |
| `SB_CARRY` | 0 | — | — |
| `SB_RAM40_4K` | 5 | 30 | 16.7% |
| `SB_MAC16` | 0 | 8 | 0.0% |
| `SB_SPRAM256KA` | 0 | 4 | 0.0% |

## Timing & Safety Checks

- **Target clock:** 12.00 MHz
- **Achieved Fmax:** 10.60 MHz (**FAIL**)
- **TMR preserved FFs (`supervisor.u_tmr_state`):** 48 / 48 (copies A=16, B=16, C=16)
- **ADR-0005 threshold:** 70.0% (3696 LCs)
- **ECP5 fallback recommended:** YES — exceeds ADR-0005 ~70% threshold; evaluate ECP5 (ULX3S).

## Per-Module Breakdown (Yosys post-synthesis)

| Module | `SB_LUT4` | `SB_CARRY` | `SB_DFF*` | `SB_RAM40_4K` | `SB_MAC16` |
|---|---:|---:|---:|---:|---:|
| `ccsds_deframer` | 321 | 0 | 134 | 1 | 0 |
| `ccsds_framer` | 303 | 0 | 126 | 2 | 0 |
| `cusum_a` | 150 | 0 | 37 | 0 | 0 |
| `cusum_b` | 175 | 0 | 52 | 0 | 0 |
| `dup_compare` | 25 | 0 | 17 | 0 | 0 |
| `echo_timer` | 86 | 0 | 71 | 0 | 0 |
| `i2c_master` | 76 | 0 | 30 | 0 | 0 |
| `icebreaker_top` | 61 | 0 | 28 | 0 | 0 |
| `logic_probe` | 754 | 0 | 141 | 2 | 0 |
| `plausibility` | 134 | 0 | 54 | 0 | 0 |
| `supervisor` | 1164 | 0 | 312 | 0 | 0 |
| `supervisor.u_tmr_state` | 113 | 0 | 64 | 0 | 0 |
| `sync2_arm` | 1 | 0 | 2 | 0 | 0 |
| `sync_pulse` | 41 | 0 | 22 | 0 | 0 |
| `timestamp_unit` | 105 | 0 | 53 | 0 | 0 |
| `uart_rx` | 57 | 0 | 34 | 0 | 0 |
| `uart_tx` | 22 | 0 | 20 | 0 | 0 |
| `zvezda_avionics_glue` | 949 | 0 | 504 | 0 | 0 |
