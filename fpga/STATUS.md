# FPGA avionics box: status (work in progress)

Work was stopped part-way through wave A. What is in the tree:

| Area | RTL | Golden model | cocotb tests | Formal |
|---|---|---|---|---|
| Host link: uart_rx/tx, crc16, ccsds_framer/deframer, timestamp_unit, sync_pulse, sync2 | yes | yes | not yet | crc16, ccsds_framer .sby written, not yet run as a set |
| DSP: fixed_mul_q, round_sat, median3, fir, ewma, plausibility, cusum_detector, echo_timer | yes | yes | not yet | plausibility .sby written |
| Supervisor, tmr_voter, dup_compare, fault_injector, config generator | not started | not started | not started | not started |
| Board top (iCEBreaker), Makefile, utilisation reports, ground decoder | not started | | | |

Checks run on what is here: `verilator --lint-only -Wall` passes on every module except two unused-bit
warnings (`ccsds_framer.v` `pay_off[8]`, `ccsds_deframer.v` `total[15:9]`). Golden models import;
`golden/ccsds.py` needs `core/` on `sys.path`. Nothing here is verified against its golden model yet.

Contract: [CONTRACTS.md](CONTRACTS.md).
