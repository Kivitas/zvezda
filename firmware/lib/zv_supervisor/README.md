# zv_supervisor — onboard FDIR supervisor (C99)

This is a portable C port of the Python reference `core/zvezda/fdir/supervisor.py`, along with
`modes.py` and `config.py`. It is the onboard FDIR L1/L2 logic for the ESP32 thermal node in
Stage 2, and the FPGA supervisor will later replace it behind the same interface. The rules are
described in `docs/modes.md` and `docs/plan.md` §4. The interface is `include/zv_supervisor.h`.

## Design

- **C99 only.** There is no heap, no clock, no OS call and no recursion. All state lives in one
  `struct zv_supervisor`. You can use `zv_static_instance()` or your own storage of `zv_sizeof()`
  bytes, aligned for `double`/`uint64_t`. The library is deterministic: the same ordered inputs
  always give the same outputs.
- **Time comes only from the arguments.** Each input takes a `uint64_t t_us` of message time.
  Every input first runs `tick()`, as `Supervisor.process()` does. `tick()` advances time and
  never moves it backwards: an earlier time is clamped to the latest one. It also runs the host
  watchdog.
- **Call it from one task.** The code is not reentrant and is not meant to be called from an
  ISR. It uses `double` arithmetic (`zv_real_t`) because the Python reference does, so every
  comparison (limits, rates, persistence, margins) comes out bit-identical. Inputs arrive as
  `float` and are widened to `double` exactly. Outputs carry `float` value/limit.
- **Function-by-function port.** Each static function is named after the Python method it
  mirrors and follows it statement by statement:

  | C function | Python method |
  |---|---|
  | `tick` | `tick` |
  | `run_self_test` | `run_self_test` |
  | `command_load` | `command_load` |
  | `thermal` | `_thermal` |
  | `plausibility` | `_plausibility` |
  | `power_check` | `_power_check` |
  | `isolate_source` | `_isolate_source` |
  | `go_blind` | `_go_blind` |
  | `go_safe`, `go_survival`, `degrade`, `apply_policy`, `shed` | the methods of the same name |

  The Python sets map to C bitmasks and flags:

  | Python | C |
  |---|---|
  | `isolated` | per-source flags + `blind_mask` + `group_iso_mask` |
  | `blind` | `blind_mask` |
  | `faulted_groups` | `faulted_mask` |
  | `_src` membership | `seen` |

- **Order of outputs.** Load groups are indexed in name order. That is the order Python iterates
  them in `_apply_policy` and `heating_groups`, so outputs come out in the same sequence. Nodes
  keep their YAML order.
- **Outputs.** Every call appends `zv_out_t` records to a caller-owned `zv_outbuf_t`:
  - `LOAD_CMD`, `EVENT` and `MODE_CHANGE` records.
  - A NULL buffer discards the outputs.
  - `zv_outbuf_clear()` resets the buffer.
  - When the buffer is full, extra outputs are counted in `dropped` instead of being stored.

  The worst case for one call is 6 + 4·n_groups outputs: a host-lost tick, then yellow, red and
  critical on one sample, which is 22 for 4 groups. `ZV_MAX_OUT` is 32, and `src/zv_config.c`
  checks at compile time that the worst case fits. **Heaters must be driven only from
  `LOAD_CMD` outputs and `zv_commanded_w()`.**

Rules implemented (all thresholds come from the generated config):

- **Mode machine:** BOOT/NOMINAL/DEGRADED/SAFE/SURVIVAL with `LEGAL_TRANSITIONS`.
  `zv_recover()` (MODE_RECOVER) is the only way back to NOMINAL. It returns `ZV_RECOVER_BREACH`
  while a node is above red or an overcurrent is active. Recovery:
  - clears isolations, blind nodes and faulted groups;
  - keeps loads that were shed switched off;
  - keeps the plausibility detectors' state;
  - restarts the watchdog.
- **Self-test:** runs at `zv_init(t_us)`, which is the first input (`self_test.auto`). With
  `auto: false`, call `zv_run_self_test()` instead.
- **Thermal limits per (node, source):**
  - The yellow event is a warning only.
  - Red and critical breaches need `persist_s` of persistence. A breach sample counts for the
    interval since that source's previous sample.
  - A source's first sample, or a sample after a gap, trips at once (fail-safe).
  - Hysteresis is `hysteresis_c`.
  - A breach on ANY trusted source trips.
  - Red goes to SAFE. Critical goes to SURVIVAL through SAFE, or straight from BOOT.
- **Power-up:** `zv_init` starts every group at `min(nominal, BOOT cap)` and emits the BOOT-cap
  LoadCommands (heater off) before the self-test. Non-switchable groups (`switchable: false` in
  the thermal config) are generated as protected and uncapped (`docs/modes.md`).
- **Onboard plausibility:** non-finite values, range, rate and stuck (`stuck_s` and
  `stuck_min_samples`) checks. Out-of-range samples are neither the rate reference nor part of
  a stuck run. A failure isolates one source (`FDIR_ISOLATE`, `detail` =
  `zv_cause_t`) and moves NOMINAL to DEGRADED.
- **Blind nodes:** a node is blind when all of its seen sources are isolated. The supervisor
  then sheds every non-protected group that heats it and blocks increases on those groups. A
  blind node in `safe_nodes` sends the rig to SAFE instead.
- **Ground L0 events (advisory):** `zv_on_external_l0()` for a source or a whole node, and
  `zv_on_external_l0_group()` for a power channel.
- **Overcurrent:** measured power above commanded + `margin_w`, continuously for `persist_s`,
  sends the rig to SAFE. An unprotected group is also shed and marked faulted.
- **Host watchdog:** no heartbeat for more than `timeout_s` sends the rig to SAFE. The watchdog
  starts at boot when `require_from_boot` is set.
- **`zv_request_load()` interlocks:**
  - A reduction is always allowed.
  - Otherwise the request is blocked for a faulted group, a hot node or a blind node.
  - For raw requests (`authorised = false`) it also checks `max_load_w`, heater groups and
    `nominal_w · hazard_load_factor`.
  - Mode caps then clamp or block the request (`FDIR_CMD_BLOCKED`, `detail` = `zv_block_t`).

### Differences from the Python reference (intentional)

| Python | C | Why |
|---|---|---|
| The first `process()` or `tick()` runs the boot actions: watchdog start and self-test | `zv_init(t_us, …)` *is* that first input | The firmware has a boot moment. Equivalent if t_us is the first message time. |
| Sources are arbitrary strings | Up to `ZV_MAX_SOURCES` (4) slots per node. Slot names come from the config (`hw.probe.{node}` on the lab rig, `sim.probe.{node}` and `ir_array` for spacecraft) | Static memory |
| Free-text `message`, `reason` and `data` fields | Codes: `code`, `action`, `severity`, `detail`, node, source and group indexes. `zv_event_name()` gives the wire code. | No strings on target. The ground side formats text. |
| A critical breach is `FDIR_LIMIT_RED` with severity CRITICAL | `ZV_EV_CRITICAL`. `zv_event_name()` returns `"FDIR_LIMIT_RED"` and severity is `ZV_SEV_CRITICAL` | The enum existed in the interface. It maps back exactly. |
| External L0 on any channel string | Only `thermal.<known node>[@source]` and `power.<group>` | Other channels have no meaning onboard |
| `TcService` passes its own `t_us` to `command_load` (not clamped when time goes backwards) | Always the clamped supervisor time | Single time base. Identical when time is monotonic. |
| Unbounded output list | Bounded buffer with a `dropped` counter | No heap |

## Config generation

`include/zv_config_gen.h` is generated. Do not edit it.

```sh
python3 tools/gen_fw_config.py                                    # lab rig (the committed header)
python3 tools/gen_fw_config.py --thermal config/thermal/spacecraft.yaml --out build/cfg/zv_config_gen.h
python3 tools/gen_fw_config.py --check                            # CI: exit 1 if stale
```

The generator reads three files: `config/fdir/supervisor.yaml`, `config/fdir/modes.yaml` and the
thermal config. You can override each one with `--rules`, `--modes` or `--thermal`. It writes:

- index macros: `ZV_NODE_<ID>`, `ZV_GROUP_<ID>` and `ZV_SOURCE_<n>`;
- the name tables, so the app can log names or map them with `zv_node_index()` and
  `zv_group_index()`;
- every threshold;
- the group→heated-node map;
- the mode caps;
- `ZV_CFG_INIT`, which `src/zv_config.c` turns into `zv_config_default`.

Floats are written in shortest round-trip form. Derived limits (yellow, and critical = red +
margin or the per-node override) are computed in Python the same way the reference computes
them. The output is deterministic, and its header comment lists the SHA-256 of each source
file. `zv_init_cfg()` accepts any other `zv_config_t`.

## Build and test (host)

```sh
cmake -S firmware/lib/zv_supervisor -B build/zv && cmake --build build/zv -j && ctest --test-dir build/zv
```

The host build produces:

- `libzv_supervisor.a` and `libzv_supervisor.so`;
- `test_zv_supervisor`, the plain-C unit tests;
- `test_zv_supervisor_asan`, the same tests built with `-fsanitize=address,undefined`.

Everything compiles with `-std=c99 -Wall -Wextra -Werror -pedantic -Wshadow -Wconversion` and
`-ffp-contract=off`, so FMA contraction cannot change rounding. CMake options:

| Option | Effect |
|---|---|
| `-DZV_CONFIG_DIR=<dir>` | Build against another generated header |
| `-DZV_BUILD_TESTS=OFF` | Libraries only |
| `-DZV_SANITIZE=OFF` | Skip the sanitizer build |

Under ESP-IDF, `CMakeLists.txt` registers the library as a component. PlatformIO picks up `src/`
and `include/` as a normal library.

## Equivalence with the Python reference

`core/tests/test_fw_equivalence.py` works like this:

1. It generates a header, builds `libzv_supervisor.so` in a temporary directory and loads it
   with ctypes. The test is skipped when cmake or a C compiler is missing.
2. It drives the C library and `zvezda.fdir.Supervisor` with identical inputs: the Python side
   through `process()`, `tick()`, `command_load()`, `recover()` and `run_self_test()`, the way
   the pipeline and the TC service call them.
3. It builds three variants:

   | Variant | Thermal config | Rules |
   |---|---|---|
   | `spacecraft` | `spacecraft.yaml` (the config the Python tests use) | Default |
   | `lab_rig` | `lab_rig.yaml` | Default |
   | `spacecraft_noauto` | `spacecraft.yaml` | `self_test.auto: false` and `require_from_boot: false`, which exercises the BOOT paths |

**Inputs.** The randomized streams are seeded. Each stream:

- focuses on a few nodes, with temperatures that drift through yellow, red and critical;
- feeds samples on up to 3 sources per node, quantized to the DS18B20 LSB;
- injects NaN, ±inf, out-of-range spikes, rate jumps and stuck sensors;
- adds power readings with parasitic loads;
- sends heartbeats with host outages;
- makes authorised and raw load requests, including hazardous, negative, NaN and
  unknown-group requests;
- tries MODE_RECOVER;
- sends ticks and ground L0 events;
- advances time with dt = 0, backwards steps and gaps.

A third of the streams run on a 0.1 s time lattice, so they hit exact persistence and timeout
boundaries. Four scripted fault sequences are also run on both configs.

**Checks after every input.** The test compares:

- the complete ordered output list: kind, t, code, node, source, group, level, action, severity,
  value and limit as float32, and cause or block reason;
- the return value;
- the mode;
- the exact double commanded load of every group;
- host-lost, blind, isolated and faulted state.

Python messages are parsed back to the C codes. The test also asserts that the streams exercised
every event code and action, every mode, every isolation cause, every block reason and every
recover result.

**Sensitivity.** The harness was checked by mutation. Each of these single-operator changes in
the C code makes the test fail:

- `>` changed to `>=` on the heartbeat, rate, power-persist and red-persist boundaries;
- hysteresis `<` changed to `<=`;
- `const_n >=` changed to `>`;
- the order of the interlocks swapped;
- the red-event deduplication removed;
- the watchdog restart on recover removed.

The current run covers 460 streams and 184,000 inputs, with about 58,000 outputs compared, and
found no divergence.

## Memory footprint

Measured on the x86-64 host (gcc 13). On 32-bit Xtensa, `double` and `uint64_t` are also 8-byte
aligned, so the sizes should be about the same.

| Item | Size |
|---|---|
| `sizeof(zv_supervisor_t)` (`zv_sizeof()`) | 4328 B: 16 nodes × 4 sources × 64 B plus groups and scalars. Shrink it with `-DZV_MAX_NODES`/`-DZV_MAX_SOURCES`. |
| `sizeof(zv_outbuf_t)` | 1544 B: 32 × 48 B. Smaller with `-DZV_MAX_OUT` if fewer groups. |
| `zv_config_default` | 1152 B (.data/.rodata) |
| Code, `-Os` | ≈ 9.5 kB on x86-64 |
| Stack | No recursion. Small fixed frames, deepest chain ≈ 6 calls. |
