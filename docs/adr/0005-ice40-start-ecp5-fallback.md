# ADR 0005: iCE40 to start, ECP5 as fallback

Status: Accepted (revisit at Stage 4)

## Context
The FPGA avionics box needs an open toolchain (Yosys, nextpnr, Verilator, SymbiYosys). The
design must fit the board. Stage 4 is the first point where fit can be measured.

## Decision
Start on the iCEBreaker (iCE40UP5K). Move to the ULX3S (ECP5) if utilisation passes about 70 %,
or if formal or TMR work needs more logic than the iCE40 offers.

## Consequences
- Lower board cost and simpler bring-up at the start.
- Utilisation is tracked in CI from Stage 4, so the switch decision is based on data.
- Porting between families costs time; the RTL keeps vendor primitives out of shared modules.
