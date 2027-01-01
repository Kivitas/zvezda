# FPGA avionics box: contracts

Plan: `docs/plan.md` "Stage 4 — FPGA avionics box". ADR: `docs/adr/0005-ice40-start-ecp5-fallback.md`.
No board is attached to the build container: everything here is verified in simulation (cocotb on
Icarus and Verilator), formally where cheap (SymbiYosys), and synthesised and placed for the
iCEBreaker (iCE40UP5K, SG48) with Yosys + nextpnr-ice40 to get utilisation and timing.

## Layout

```
fpga/
├── rtl/            # synthesisable Verilog-2005 (one module per file, file name = module name)
├── golden/         # pure-integer Python reference models (package `golden`)
├── tb/             # cocotb testbenches, one directory per module or group, plus tb/conftest helpers
├── formal/         # SymbiYosys .sby files + property wrappers
├── boards/icebreaker/  # top.v, pins .pcf, Makefile targets for synth/pnr/pack
├── reports/        # generated utilisation + timing (committed summary JSON only)
└── Makefile        # sim, formal, synth, report, all
```

Golden models live in `fpga/golden/` as a plain package `golden` (add `fpga/` to `sys.path` in tests).
They use Python ints only (no floats, no numpy) so they define the bit-exact behaviour.

## Toolchain (installed in the container)

iverilog 12, Verilator 5.020, Yosys 0.33, nextpnr-ice40, icestorm (icepack), SymbiYosys (`sby`, built
for yosys 0.33) with z3 and boolector, cocotb 2.1 (`pip`). Tests run with pytest via
`cocotb_tools.runner` (cocotb 2.x API), default simulator icarus; Verilator must also pass for
modules marked "verilator" in their test file. Tests are collected from `fpga/tb` by `make -C fpga sim`
and by `cd core && python -m pytest ../fpga/tb` — keep runtime per module under ~20 s.

## RTL conventions

- Verilog-2005 that Yosys, Icarus and Verilator (`-Wall`, lint clean or explicitly waived in the file) all accept. No SystemVerilog in `rtl/`.
- One clock `clk` (12 MHz on iCEBreaker; parameter `CLK_HZ`, default 12_000_000), synchronous active-high reset `rst`.
- Streaming: `*_valid` / `*_ready` handshake (AXI-stream-like, transfer when both high), data held stable while `valid && !ready`.
- All parameters have defaults; widths are parameters where cheap.
- No initial blocks in synthesisable logic except where iCE40 needs RAM init; reset defines state.
- Async inputs pass through a 2-FF synchroniser (`sync2.v`).

## Number formats (shared by RTL, golden and ground decoder)

| Quantity | Type | LSB | Notes |
|---|---|---|---|
| Temperature | int16 | 1/128 °C | ±256 °C range; DS18B20's 1/16 °C is exact in it |
| Temperature residual | int16 | 1/128 °C | saturating |
| Power | uint16 | 1 mW | 0–65.535 W |
| Time | uint48 counter in µs, sent as uint64 | 1 µs | `timestamp_unit`; wraps after ~8.9 years |
| Echo time | uint32 | 1 µs | `echo_timer` |
| Q-format filter coefficients | int16 Q1.15 | 2^-15 | `fixed_mul_q` rounds half away from zero, saturates |

Rounding: products are rounded *half away from zero* then saturated to the output width; the golden
model's `fixed_mul_q(a, b, frac=15, width=16)` is the definition.

## Link to the host (UART, 115200 8N1 default, parameter `BAUD`)

CCSDS Space Packets exactly as `core/zvezda/ccsds/packet.py` (6-byte primary header, 8-byte µs time,
payload, CRC-16/CCITT-FALSE over every preceding byte), but the payload is a **fixed big-endian
layout** (network order, like the headers), not protobuf. The ground decoder
(`core/zvezda/fpga/`) turns them into `Envelope`s with `kind=FPGA`.

### FPGA → host (TM), APIDs 0x200–0x27F

| APID | Name | Payload (big-endian) |
|---|---|---|
| 0x210 | THERMAL | `u8 node_id, u8 flags, i16 temp` (flags bit0 valid, bit1 range_fail, bit2 rate_fail, bit3 stuck) |
| 0x211 | POWER | `u8 group_id, u8 flags, u16 power_mw` (flags bit0 valid, bit1 overcurrent, bit2 faulted, bit3 shed, bit4 protected) |
| 0x220 | EVENT | `u16 code, u8 severity(0 info,1 yellow,2 red), u8 channel_id, i32 value, i32 limit` |
| 0x221 | MODE | `u8 from_mode, u8 to_mode, u16 reason_code` |
| 0x230 | HK | `u8 mode, u8 load_mask, u8 shed_mask, u8 flags, u16 heater_duty_q10, u16 tmr_mismatch_count, u16 dup_mismatch_count, u16 rx_crc_errors, u32 uptime_s` |
| 0x240 | TC_ACK | `u16 tc_apid, u16 tc_seq, u8 status(0 accepted,1 completed,2 rejected), u8 reason` |
| 0x260 | ECHO | `u8 channel, u8 flags, u32 echo_us` |
| 0x261 | CUSUM | `u8 channel, u8 flags, i16 residual, u32 g_pos, u32 g_neg` |
| 0x270 | PROBE | `u16 index, u16 count, n×u32 samples` (logic_probe dump chunks; canonical word layout below) |

Canonical `0x270 PROBE` 32-bit sample word layout (triggerable event bits placed in `[15:0]` for `logic_probe.v`'s `probe_in[15:0] & trigger_mask`):

| Bits | Signal | Notes |
|---|---|---|
| `[2:0]` | `mode` | 0 BOOT .. 4 SURVIVAL |
| `[3]` | `heater_gate` | gated heater enable |
| `[4]` | `tmr_mismatch` | trigger mask `0x0010` |
| `[5]` | `dup_mismatch` | trigger mask `0x0020` |
| `[6]` | `fi_active` | trigger mask `0x0040` |
| `[7]` | `inject_mode` | 1 in replay-injection mode |
| `[15:8]` | `tmr_state_a[7:0]` | TMR copy A low byte |
| `[23:16]` | `tmr_state_b[7:0]` | TMR copy B low byte |
| `[31:24]` | `tmr_state_c[7:0]` | TMR copy C low byte |

Mode codes: 0 BOOT, 1 NOMINAL, 2 DEGRADED, 3 SAFE, 4 SURVIVAL (same order as `zvezda.fdir.modes`).

### Host → FPGA (TC), APIDs 0x280–0x2FF (packet type bit = 1)

| APID | Name | Payload |
|---|---|---|
| 0x280 | SET_LOAD | `u8 group_id, u8 authorised, u16 power_mw` |
| 0x281 | HEARTBEAT | empty |
| 0x282 | MODE_RECOVER | empty |
| 0x283 | INJECT_SAMPLE | `u8 kind(0 thermal,1 power,2 residual), u8 id, u16 value (i16 for thermal/residual), u32 t_us` (replay-injection mode; tick advances on `Δt >= SUP_TICK_DIV_MS × 1000 µs`, multi-tick jumps pulse `sup_tick_ms_inj` once) |
| 0x284 | FAULT_INJECT | `u8 target(0 tmr_a,1 tmr_b,2 tmr_c,3 dup_b), u8 bit, u16 reserved` (requires `FAULT_INJECT_EN=1` and `arm_switch=1`; otherwise rejected with `TC_ACK` status 2) |
| 0x285 | PROBE_ARM | `u16 trigger_mask, u16 pre_samples` |
| 0x286 | SET_INJECT_MODE | `u8 on` (replay-injection: external sensor inputs ignored, samples come from INJECT_SAMPLE; entering mode clears `inject_time_us`, `last_tick_t_us`, and `dup_b_mask`). **Bench-only:** accepted only when build parameter `REPLAY_EN=1`; otherwise rejected with `TC_ACK` status 2, reason 17 `DISABLED` (iCEBreaker board build: `REPLAY_EN=0`). While inject mode is active the physical heater output (`heater_gate_o`, `load_enable_o[2]`) is forced to 0 |
| 0x287 | LIDAR_SECTORS | `u16 left_mm, u16 front_mm, u16 right_mm, u8 valid_mask` (unsigned 1 mm LSB; `valid_mask` bits `[2:0]` = `{right, front, left}`; `0xFFFF` = invalid; feeds `fusion_vote` on ECP5 target per ADR-0005) |

A TC with a bad CRC is dropped and counted (`rx_crc_errors`); a well-formed TC that fails a check gets
TC_ACK status 2. Event codes: reuse the names in `zvezda.fdir` (map in `golden/codes.py`, mirrored in
`rtl/zv_codes.vh` and `core/zvezda/fpga/codes.py`; one generator or a test keeps them in sync).

## Supervisor (FPGA version of the onboard L1/L2 supervisor)

Same behaviour *at decision level* as `core/zvezda/fdir/supervisor.py` for the lab rig config, in
integer arithmetic. Inputs: thermal and power samples (from sensor front-ends or INJECT_SAMPLE),
heartbeat and recover TCs, SET_LOAD TCs. Outputs: per-group load enable/limit, heater PWM gate, mode,
events. Limits/persistence/hysteresis come from a generated header `rtl/zv_sup_cfg.vh` produced from
the same YAML (`config/thermal/lab_rig.yaml`, `config/fdir/supervisor.yaml`, `config/fdir/modes.yaml`)
by `tools/gen_fpga_config.py` (with `--check`, like `tools/gen_fw_config.py`).

Required properties (formal where marked):
- **F1 (formal):** if any valid sample of a safe-node is above its red limit for the persistence time, the heater gate is 0 from then on until MODE_RECOVER is accepted *and* every safe-node is back below red − hysteresis.
- **F2 (formal):** heater gate is 0 in SAFE and SURVIVAL, and 0 during and after reset until a SET_LOAD is accepted in NOMINAL.
- **F3 (formal):** heartbeat missing for `heartbeat_timeout` → SAFE.
- Power-up: all loads at BOOT caps (heater 0).

The mode/limit state registers are triplicated through `tmr_voter`; the residual/CUSUM pipeline uses
`dup_compare`. A second small `tmr_reg` (`u_tmr_aux`) triplicates the heartbeat countdown `hb_rem`
and a 1-bit `heater_en` flag; the heater-on decision (`heater_gate`, registered from the voted next
state) depends only on voted state, so an SEU in the unprotected 16-bit heater command can change the
reported power/duty but can never turn the heater on from 0 (formal `supervisor.sby` task `prove_seu`). A single bit flip in one TMR copy never changes an output (ZV-FDIR-003, formal on the
voter + cocotb with `fault_injector`).

## Bit-exact claim

In replay-injection mode the same INJECT_SAMPLE stream gives byte-identical TM from the golden model,
Icarus, and Verilator. Live asynchronous inputs are not expected to be bit-exact.

## Bring-up & hardware notes

- **Live I²C polling is currently a bring-up stub:** `zvezda_avionics.v` periodically triggers a read
  from address `0x48` on `hk_tick_live`, but there is no live thermal/power sensor decoding into
  `supervisor.v` yet. Full closed-loop thermal/power evaluation currently uses `INJECT_SAMPLE`.
- **Replay multi-tick jumps:** In replay-injection mode, `INJECT_SAMPLE` advances `last_tick_t_us`
  and pulses `sup_tick_ms_inj` at most **once** per packet when `t_us - last_tick_t_us >= SUP_TICK_DIV_MS × 1000 µs`
  (jumps spanning multiple ticks are not expanded into multiple pulses).
- **32-bit replay `t_us` wrap limit:** `TC 0x283 INJECT_SAMPLE` carries a 32-bit unsigned `t_us`
  (1 µs LSB), which wraps after 2^32 µs (**~71.6 min**). Because tick advancement compares unsigned
  `t_us >= last_tick_t_us`, a continuous replay session must stay within `[0, 2^32 - 1] µs` (or
  re-issue `SET_INJECT_MODE(1)` to clear `inject_time_us` and `last_tick_t_us`).
- **Single-channel `plausibility` scope:** `zvezda_avionics.v` instantiates one shared
  `plausibility.v` instance across all thermal nodes in replay-injection mode, so interleaved
  multi-node `INJECT_SAMPLE` streams share one rate/stuck reference. Multi-node banked plausibility
  is queued for the ECP5 migration per ADR-0005.
- **Replay-injection is bench-only:** `zvezda_avionics` defaults to `REPLAY_EN=0` and `FAULT_INJECT_EN=0`;
  testbenches and the Verilator replay set both to 1 explicitly. In inject mode the supervisor tick (and
  the heartbeat watchdog) advances only on `INJECT_SAMPLE`, which is why the physical heater pin is
  forced to 0 there (formal `avionics_safety.sby`).
- **Board defaults & external passives:** `boards/icebreaker/top.v` defaults to `FAULT_INJECT_EN(0)`, `REPLAY_EN(0)`,
  `SUP_TICK_DIV_MS(500)`, `HB_TIMEOUT_TICKS(11)` (guaranteeing `> 5.0 s` heartbeat timeout without
  starving the shared tick divider), and `CUSUM_G_W(17)`. Hardware requires an external 10 kΩ
  pull-down resistor on `arm_switch` and external 2.2–4.7 kΩ pull-ups on `i2c_scl`/`i2c_sda`.

## Stage 5: Fusion voter (`fusion_vote.v`, standalone per ADR-0005)

Per ADR-0005 (`docs/adr/0005-ice40-start-ecp5-fallback.md`), `fusion_vote.v` is **not** instantiated
in the iCE40UP5K `zvezda_avionics.v` top because `fpga/reports/utilization.json` already reports
**5,235 / 5,280 LCs (99.2%)** and **9.97 MHz < 12.0 MHz** (`ecp5_fallback_recommended: true`).
Instead, `fpga/rtl/fusion_vote.v` is standalone-verified against `fpga/golden/fusion_vote.py`
(cocotb on Icarus, `verilator --lint-only -Wall`, and `yosys synth_ice40` stat) and ready for the
ULX3S/ECP5 migration alongside TC `0x287 LIDAR_SECTORS`.

- **Parameters:** `N_SECTORS = 3`, `DISAGREE_THRESH_MM = 16'd300` (30 cm), `PROX_WARN_MM = 16'd500` (50 cm), `INVALID_MM = 16'hFFFF`.
- **Sector packing:** sector `s` occupies `[16*s +: 16]` (default `[left=0, front=1, right=2]`).
- **Active qualifiers (`*_valid` authoritative):** `sonar_ok = sonar_valid & ~sonar_isolated`, `lidar_ok = lidar_valid`, `radar_ok = radar_valid`.
- **Behaviour (1-cycle registered latency, `out_valid <= in_valid`):**
  - `fused_mm[16*s +: 16]`: minimum unsigned 16-bit mm range across active non-isolated sensors (`INVALID_MM` if none).
  - `disagree[s]`: high iff `sonar_ok[s] && lidar_ok[s] && (|sonar_mm[s] - lidar_mm[s]| > DISAGREE_THRESH_MM)` (radar serves as range/proximity fallback and does not raise `disagree`; isolating sonar clears `disagree[s]` and raises `degraded`).
  - `prox_warn[s]`: high iff sector is not blind, `fused_mm[s] != INVALID_MM`, and `fused_mm[s] < PROX_WARN_MM`.
  - `degraded`: `|sonar_isolated`.
  - `blind[s]`: high iff no active non-isolated sensor sees sector `s`.
  - On `rst=1`: `out_valid=0`, `fused_mm={N_SECTORS{INVALID_MM}}`, `disagree=0`, `prox_warn=0`, `degraded=0`, `blind={N_SECTORS{1'b1}}`. When `in_valid=0`, `out_valid` clears and registered data outputs hold.
