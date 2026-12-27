# ZVEZDA thermal node (`node1`, ESP32-S3)

DS18B20 probes + 2x INA226 + heater MOSFET + ARM switch, running the onboard FDIR supervisor
(`lib/zv_supervisor`). Contract: `CONTRACTS.md` "Stage 2"; wire conventions: `docs/hil.md`.
Built and tested on the host only: **never run on real hardware yet.**

## Safety (read first)

- **Never leave the rig powered unattended.** Current-limited PSU, fused heater supply, no LiPo.
- **Thermal fuse:** a one-shot thermal fuse, in series with the heater and bonded to the heated
  plate, is mandatory. Software cannot see it and must not be relied on instead of it.
- **ARM switch is a hardware AND:** the gate driver input must be `PWM AND ARM` in hardware
  (logic gate or a series switch in the gate path), so the heater cannot turn on with the switch
  open whatever the firmware does. The firmware also forces the output to 0 when ARM is off.
- **External 10 kOhm pull-down** on the gate: GPIOs float during reset and flashing.
- Check with a meter that the heater is off with ARM open *before* bonding the heater to a plate.

The firmware drives the heater only when all of these hold: the supervisor commanded it
(LOAD_CMD), ARM is on, and every probe on the heated node (`panel_pz`) read correctly in its
last cycle, no more than 3 s ago. Opening ARM also zeroes the command, so closing it again does
not resume heating. A hung supervisor task resets the chip (task watchdog, 3 s).

## Wiring

GPIOs come from `config/hw/node1.yaml`.

| GPIO | Signal | Notes |
|---|---|---|
| 4 | DS18B20 data (1-Wire) | 4.7 kOhm pull-up to 3V3; powered mode (VDD to 3V3), not parasitic |
| 5 | Heater PWM, 1 kHz | to gate driver via the hardware AND; 10 kOhm pull-down |
| 6 | ARM switch | closed = 3V3 (active high); internal pull-down |
| 7 | Sync pulse input | reserved, unused |
| 8 | I2C SDA | both INA226; use 4.7 kOhm pull-ups |
| 9 | I2C SCL | |

| INA226 | Address | Where |
|---|---|---|
| `bus_5v` | 0x40 (A0=A1=GND) | high side of the 5 V rail, VBUS on the load side |
| `heater_1` | 0x41 (A0=VS) | high side of the heater supply, **VBUS on the supply side of the MOSFET** (so V x average I = average PWM power) |

Set the real shunt values, calibration gains and heater resistance in `config/hw/node1.yaml`, then
run `python3 firmware/tools/gen_hw_config.py`.

## Build, test, flash

```sh
cd firmware
pio run -e esp32s3                 # ESP-IDF 5.5 (platform espressif32@6.12.0)
pio test -e native                 # portable logic on the host
pio run -e esp32s3 -t upload -t monitor
```

CMake host build: `cmake -S firmware/host -B firmware/host/build && cmake --build
firmware/host/build && ctest --test-dir firmware/host/build`. Cross-check against Python:
`cd core && python -m pytest tests/test_fw_ccsds_vectors.py`.

Probe ROM codes: the node prints them at boot (`rom: "28..."`). Plug in one probe at a time (or
warm one by hand), copy each code to its node in `config/hw/node1.yaml`, regenerate, reflash.
A probe left at all zeros counts as a failed sensor; delete entries for nodes without a probe.

After editing `config/fdir/*` or `lab_rig.yaml`: `python3 tools/gen_fw_config.py` (supervisor) and
`python3 firmware/tools/gen_hw_config.py`. After editing the proto:
`sh firmware/tools/gen_nanopb.sh`.

## Credentials

No secrets belong in git. Either:

- **NVS (preferred):** copy `nvs_secrets.example.csv` to `nvs_secrets.csv` (git-ignored), fill it
  in, then:

  ```sh
  pip install esp-idf-nvs-partition-gen esptool
  python -m esp_idf_nvs_partition_gen generate nvs_secrets.csv nvs_secrets.bin 0x6000
  esptool.py --chip esp32s3 write_flash 0x9000 nvs_secrets.bin
  ```

  (offset and size match `partitions.csv`).
- **menuconfig:** `pio run -e esp32s3 -t menuconfig`, menu "ZVEZDA node credentials". The values
  end up in `sdkconfig.esp32s3` (git-ignored) and in the firmware image.

NVS values win over menuconfig. Flash is not encrypted: treat the board as holding the password.
Broker users and ACL: `docs/hil.md` (the node's user name is `node1`).

## Behaviour notes

- The supervisor starts once MQTT is connected (or after 30 s), so Wi-Fi connect time does not
  count against the 5 s heartbeat timeout. Without a 1 Hz `ground_heartbeat` it goes SAFE.
- Self-test fails (-> SURVIVAL) if no 1-Wire device answers or an INA226 is missing.
- Probe reads: one retry per cycle. A failed cycle publishes NaN and gates the heater, but the
  supervisor is told only after `probe_fail_cycles` (default 3) in a row, because it isolates the
  probe until `MODE_RECOVER`. Housekeeping `probe_crc_fail` counts failed read attempts.
- At power-up every output is off; only the heater is actuated, and only from the supervisor's
  `LOAD_CMD`. The `LoadCommand`s published at start are the supervisor's bookkeeping (nominal
  loads), for the ground twin, as the virtual rig sends them.
- `tools/zv_finite_shim.h` works around a name clash (`finite`) between `zv_supervisor.c` and
  newlib; without it the ESP32 build fails.
- `TcReport.tc_id` is the telecommand envelope's `seq`. Retained messages are ignored; QoS 1
  duplicates run once.
