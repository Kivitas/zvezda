# Timing and time sync

Source: `docs/plan.md` section 5.3. All models run on message time (`t_us`, integer microseconds
on the aligned timeline), never on the wall clock (section 5.4).

## Sources and expected accuracy

| Source | Stamped by | Expected uncertainty | Notes |
|---|---|---|---|
| FPGA wired sensors (echo timing, INA226, probes) | FPGA counter | microseconds | Reference clock for the rig |
| ESP32 over Wi-Fi | ESP32 clock, offset from NTP-style exchange | about 1 to 10 ms, occasional spikes | Keep lowest round-trip samples; fit drift by linear regression; each message reports its uncertainty |
| ESP32 with wired sync pulse | FPGA sync pulse (PPS-style GPIO) | well under 1 ms | Offset measured and plotted in the UI |

## Budget

- Object speed 1 m/s: 10 ms of timing error is about 1 cm. That is fine for this rig.
- Thermal signals change over seconds, so millisecond errors do not matter for the twin.
- Physics step in SIM is 100 ms (10 Hz).

## Rules

- Every message carries its time source and uncertainty.
- Anomaly, fusion and autopsy stages are pure functions of the ordered input stream.
