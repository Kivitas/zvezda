# ZVEZDA FPGA Avionics Link & Protocol (`docs/fpga-link.md`)

Contracts: [`fpga/CONTRACTS.md`](../fpga/CONTRACTS.md) · Telemetry dictionary: [`docs/telemetry-dictionary.md`](telemetry-dictionary.md) · Status: [`fpga/STATUS.md`](../fpga/STATUS.md) · ADR: [`docs/adr/0005-ice40-start-ecp5-fallback.md`](adr/0005-ice40-start-ecp5-fallback.md).

## 1. Physical Link & CCSDS Space Packet Framing

- **UART interface:** `115200 8N1` default (`parameter BAUD = 115200`, `CLK_HZ = 12_000_000` on iCEBreaker; simulation testbenches override `BAUD = 3000000` for speed). Async RX pins pass through a 2-FF synchroniser (`sync2.v`).
- **CCSDS 133.0-B Space Packet wire format** (`ccsds_framer.v` / `ccsds_deframer.v`, matching [`core/zvezda/ccsds/packet.py`](../core/zvezda/ccsds/packet.py)):
  1. **Primary header (6 bytes, big-endian):** version `0`, packet type (`0` = TM FPGA → host, `1` = TC host → FPGA), secondary-header flag `1`, 11-bit APID (`0x200–0x27F` TM, `0x280–0x2FF` TC), sequence flags `0b11` (unsegmented), 14-bit sequence count, 16-bit data-length minus 1.
  2. **Secondary header (8 bytes, big-endian):** on-board timestamp in microseconds (`uint64`, `1 µs` LSB from the 48-bit free-running `timestamp_unit` counter, or `inject_time_us` in replay-injection mode).
  3. **Payload (fixed big-endian binary layout):** network byte order, not Protobuf. Decoded on the host by [`core/zvezda/fpga/decoder.py`](../core/zvezda/fpga/decoder.py) and [`core/zvezda/fpga/ingest.py`](../core/zvezda/fpga/ingest.py) into standard `Envelope` messages with `kind = SourceKind.FPGA`.
  4. **Trailer (2 bytes, big-endian):** CRC-16/CCITT-FALSE (`poly = 0x1021`, `init = 0xFFFF`, no reflection, no final XOR) computed over every preceding byte (`crc16.v`). A TC with a bad CRC is dropped and increments `rx_crc_errors` in `0x230 HK`; a well-formed TC failing a check receives `0x240 TC_ACK` status `2` (`REJECTED`).
- **Mode enum `+1` offset:** FPGA UART frames (`0x221 MODE`, `0x230 HK`) encode `BOOT..SURVIVAL` as `0..4` (`zvezda.fdir.modes` order), whereas Protobuf `enum Mode` (`proto/zvezda.proto`) reserves `0 = MODE_UNSPECIFIED` and encodes `BOOT..SURVIVAL` as `1..5`. The ground decoder applies the `+1` / `-1` offset automatically.

## 2. Fixed-Point Number Formats

| Quantity | Wire Type | LSB / Format | Notes |
|---|---|---|---|
| Temperature | `int16` | `1/128 °C` | `±256 °C` range; DS18B20 `1/16 °C` LSB is exact |
| Temperature residual | `int16` | `1/128 °C` | Saturating |
| Power | `uint16` | `1 mW` | `0–65.535 W` |
| Timestamp | `uint48` counter → `uint64` | `1 µs` | `timestamp_unit`; wraps after ~8.9 years |
| Echo time | `uint32` | `1 µs` | `echo_timer` capture |
| Filter coefficients | `int16` Q1.15 | `2^-15` | `fixed_mul_q` rounds half away from zero, saturates |

## 3. Complete TM / TC APID Table (`0x210–0x287`)

See [`docs/telemetry-dictionary.md`](telemetry-dictionary.md) §2 for generated field/unit verification against `fpga/CONTRACTS.md` and `fpga/golden/codes.py`.

### FPGA → Host Telemetry (`TM`, APIDs `0x210–0x270`)

| APID | Name | Payload Layout (big-endian) | Notes / Units |
|---|---|---|---|
| `0x210` | `THERMAL` | `u8 node_id, u8 flags, i16 temp` | `flags`: bit0 `valid`, bit1 `range_fail`, bit2 `rate_fail`, bit3 `stuck`; `temp`: `1/128 °C` |
| `0x211` | `POWER` | `u8 group_id, u8 flags, u16 power_mw` | `flags`: bit0 `valid`, bit1 `overcurrent`, bit2 `faulted`, bit3 `shed`, bit4 `protected`; `1 mW` |
| `0x220` | `EVENT` | `u16 code, u8 severity, u8 channel_id, i32 value, i32 limit` | `severity`: `0` info, `1` yellow, `2` red; `code` from `zv_codes.vh` (`0x0101–0x0402`: `0x01xx` FDIR, `0x02xx` plausibility, `0x03xx` anomaly, `0x04xx` SEU); `1/128 °C` or `1 mW` |
| `0x221` | `MODE` | `u8 from_mode, u8 to_mode, u16 reason_code` | Mode enum `0..4` (`BOOT..SURVIVAL`) |
| `0x230` | `HK` | `u8 mode, u8 load_mask, u8 shed_mask, u8 flags, u16 heater_duty_q10, u16 tmr_mismatch_count, u16 dup_mismatch_count, u16 rx_crc_errors, u32 uptime_s` | `heater_duty_q10`: Q0.10 (`2^-10`); SEU & CRC counters |
| `0x240` | `TC_ACK` | `u16 tc_apid, u16 tc_seq, u8 status, u8 reason` | `status`: `0` accepted, `1` completed, `2` rejected |
| `0x260` | `ECHO` | `u8 channel, u8 flags, u32 echo_us` | `echo_us`: `1 µs` ultrasonic time-of-flight |
| `0x261` | `CUSUM` | `u8 channel, u8 flags, i16 residual, u32 g_pos, u32 g_neg` | `residual`: `1/128 °C`; `g_pos`/`g_neg`: fixed-point `uint32` (`CUSUM_G_W = 17` internally) |
| `0x270` | `PROBE` | `u16 index, u16 count, n×u32 samples` | `logic_probe` capture dump chunks (32-bit canonical word layout below) |

### Host → FPGA Telecommands (`TC`, APIDs `0x280–0x287`)

| APID | Name | Payload Layout (big-endian) | Notes / Interlocks |
|---|---|---|---|
| `0x280` | `SET_LOAD` | `u8 group_id, u8 authorised, u16 power_mw` | `1 mW` LSB; gated by mode caps and `authorised` interlock |
| `0x281` | `HEARTBEAT` | *(empty)* | Resets onboard watchdog (`HB_TIMEOUT_TICKS = 11` → `(5.0, 5.5] s`), triggers `0x230 HK` |
| `0x282` | `MODE_RECOVER` | *(empty)* | Requests recovery to `NOMINAL`; rejected (`TC_ACK` status `2`) while any breach is active |
| `0x283` | `INJECT_SAMPLE` | `u8 kind, u8 id, u16 value, u32 t_us` | `kind`: `0` thermal (`i16`), `1` power (`u16`), `2` residual (`i16`); advances tick once per `Δt >= SUP_TICK_DIV_MS × 1000 µs` |
| `0x284` | `FAULT_INJECT` | `u8 target, u8 bit, u16 reserved` | `target`: `0` `tmr_a`, `1` `tmr_b`, `2` `tmr_c`, `3` `dup_b`; requires `FAULT_INJECT_EN=1` and `arm_switch=1` |
| `0x285` | `PROBE_ARM` | `u16 trigger_mask, u16 pre_samples` | Arms `logic_probe.v` against `probe_in[15:0] & trigger_mask` |
| `0x286` | `SET_INJECT_MODE` | `u8 on` | `1` = deterministic replay-injection mode (ignores external sensors, clears `inject_time_us`, `last_tick_t_us`, `dup_b_mask`). **Bench-only:** accepted only if built with `REPLAY_EN=1`, else `TC_ACK` status `2` reason `17` (`DISABLED`); the iCEBreaker board build uses `REPLAY_EN=0`. Physical heater output forced to `0` while active |
| `0x287` | `LIDAR_SECTORS` | `u16 left_mm, u16 front_mm, u16 right_mm, u8 valid_mask` | `1 mm` LSB (`0xFFFF` invalid); `valid_mask[2:0] = {right, front, left}`; feeds `fusion_vote` on ECP5 target per ADR-0005 |

## 4. Deterministic Replay-Injection Protocol & Bit-Exact Proof

> **Honest Framing:** Bit-exact equivalence between the Python golden model, RTL simulation, and FPGA applies **strictly in deterministic replay-injection mode** (`0x286 SET_INJECT_MODE` + `0x283 INJECT_SAMPLE`). Live asynchronous sensor inputs and wall-clock UART arrivals are not expected to be bit-exact.

> **Bench-only (`REPLAY_EN`):** replay-injection exists only in builds with `REPLAY_EN=1` (simulation, Verilator harness, bench images). In inject mode the supervisor tick, and therefore the `HEARTBEAT` watchdog, advances only on `INJECT_SAMPLE`, so the physical heater outputs (`heater_gate_o`, `load_enable_o[2]`) are forced to `0` for as long as inject mode is active. `0x230 HK` flags/duty and `0x270 PROBE` bit 3 still report the supervisor's internal heater decision, which keeps replay byte-exact. The flight/board build (`REPLAY_EN=0`) rejects `SET_INJECT_MODE` with reason `DISABLED`. A `REPLAY_EN=1` image no longer fits the iCE40UP5K (5,293 / 5,280 LCs), so hardware replay needs the ECP5 target.

1. Host sends `0x286 SET_INJECT_MODE(on=1)` to detach live sensor inputs and zero `inject_time_us`, `last_tick_t_us`, and `dup_b_mask`.
2. Host streams `0x283 INJECT_SAMPLE` packets with explicit message timestamps `t_us`. When `t_us - last_tick_t_us >= SUP_TICK_DIV_MS × 1000 µs`, `sup_tick_ms_inj` pulses **once** per packet (multi-tick jumps are not expanded into multiple pulses).
3. **1,056 B / 42 TM packet bit-exact proof:** The 19-TC replay scenario in [`fpga/tb/test_avionics_replay.py`](../fpga/tb/test_avionics_replay.py) (exercising `SET_INJECT_MODE`, `HEARTBEAT`, `PROBE_ARM`, `SET_LOAD`, nominal thermal/power telemetry, `FAULT_INJECT` on TMR and `dup_compare`, bad-CRC drop, and thermal red-limit breach → `SAFE`) produces **100 % byte-identical CCSDS TM output (1,056 bytes, 42 TM packets)** across:
   - Python pure-integer golden model ([`fpga/golden/avionics.py`](../fpga/golden/avionics.py)),
   - Icarus Verilog 12.0 (`make -C fpga sim`), and
   - Native Verilator 5.020 C++ harness ([`fpga/tb/verilator_replay_tb.cpp`](../fpga/tb/verilator_replay_tb.cpp), `make -C fpga sim-verilator`).

## 5. Logic Probe (`0x270 PROBE`), `0x285 PROBE_ARM`, and VCD Workflow

Triggerable event bits are placed in `[15:0]` of the canonical 32-bit `0x270 PROBE` sample word so `logic_probe.v` triggers on `(probe_in[15:0] & trigger_mask) != 0`:

| Bits | Signal | `0x285 PROBE_ARM` Trigger Mask / Notes |
|---|---|---|
| `[2:0]` | `mode` | `0 BOOT` .. `4 SURVIVAL` |
| `[3]` | `heater_gate` | Gated heater enable (`0x0008`) |
| `[4]` | `tmr_mismatch` | `0x0010` — fires when `u_tmr_state` copies disagree |
| `[5]` | `dup_mismatch` | `0x0020` — fires when `cusum_a` ≠ `cusum_b` |
| `[6]` | `fi_active` | `0x0040` — fault-injection pulse active |
| `[7]` | `inject_mode` | `0x0080` — `1` in replay-injection mode |
| `[15:8]` | `tmr_state_a[7:0]` | TMR copy A low byte |
| `[23:16]` | `tmr_state_b[7:0]` | TMR copy B low byte |
| `[31:24]` | `tmr_state_c[7:0]` | TMR copy C low byte |

**VCD workflow:** Arming `0x285 PROBE_ARM(trigger_mask=0x0010, pre_samples=3)` captures pre- and post-trigger samples around an injected `0x284 FAULT_INJECT` SEU, streams chunks back over `0x270 PROBE`, and exports [`recordings/fpga_seu_masking.vcd`](../recordings/fpga_seu_masking.vcd) via [`core/zvezda/fpga/vcd.py`](../core/zvezda/fpga/vcd.py) for inspection in GTKWave or Mission Control's **VCD Viewer** panel.

## 6. Wired Sync Pulse & Bring-Up Caveats

- **Wired sync pulse (`sync_pulse.v`):** Drives a PPS-style GPIO pulse from the FPGA `timestamp_unit` timebase to ESP32 remote terminals, tightening cross-node time alignment from `1–10 ms` (Wi-Fi NTP-style) to well under `1 ms` (see [`docs/timing.md`](timing.md)).
- **Live I²C polling stub caveat:** `i2c_master.v` in `zvezda_avionics.v` currently polls address `7'h48` on `hk_tick_live` and discards the returned bytes; live thermal/power sensor decoding into `supervisor.v` is not yet wired. On live hardware without `INJECT_SAMPLE`, heater cutoff currently relies on the `HEARTBEAT` watchdog (`> 5 s`), while closed-loop thermal/power FDIR on the FPGA is verified via `0x286`/`0x283` replay-injection. Unintegrated DSP blocks (`median3`, `fir`, `ewma`, `fixed_mul_q`, `round_sat`) are standalone-verified in cocotb/golden tests only.

## 7. ADR-0005 Summary: iCE40UP5K → ULX3S (ECP5)

Per [`docs/adr/0005-ice40-start-ecp5-fallback.md`](adr/0005-ice40-start-ecp5-fallback.md), the iCEBreaker (`iCE40UP5K-SG48`) target serves as the Stage 4 evaluation platform and moves to ULX3S (`ECP5`) if utilization exceeds `~70 %` (`3,696 LCs`) or timing/TMR expansion runs out of headroom. Measured [`fpga/reports/utilization.json`](../fpga/reports/utilization.json) reports:

- **Logic cells:** `5,235 / 5,280` (`99.2 %`, exceeds `70 %` threshold). This is the pre-C1/I1 snapshot, in which the board image still contained the replay datapath. The current board build (`REPLAY_EN=0`) is `3,120 / 5,280` LCs at `14.5 MHz` because Yosys removes the plausibility/CUSUM/DMR and sample paths that only `INJECT_SAMPLE` fed; see `fpga/STATUS.md`
- **Primitives:** `4,651 SB_LUT4`, `1,724 SB_DFF*`, `5 / 30 SB_RAM40_4K`, `48 / 48` `u_tmr_state` FFs preserved (`A=16, B=16, C=16`), `cusum_a=53 / cusum_b=53` DMR FFs preserved
- **Timing:** `Fmax = 9.97 MHz` vs `12.00 MHz` target (`timing_met: false`)
- **Decision:** **`ecp5_fallback_recommended: true`** — Stage 5 `fusion_vote.v` (`628 SB_LUT4`, `59 FFs`, `231 SB_CARRY` standalone), TC `0x287 LIDAR_SECTORS`, and banked multi-node `plausibility` are held for the ULX3S/ECP5 migration rather than squeezed into the 99 %-full iCE40UP5K image.
