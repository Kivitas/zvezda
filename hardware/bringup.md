# Heater board bring-up and test

For [heater_board](heater_board/README.md). Work in order and stop at any failed step. Tick each box and
write down the readings. Read [../docs/safety.md](../docs/safety.md) first.

**Rules:** a person stays with the rig whenever it is powered; heater power off before changing wiring;
nothing flammable under or over the plate; never heat TF1 on purpose.

Tools: DMM, current-limited PSU, scope (recommended), hot-air gun, the ground software of
[../docs/hil.md](../docs/hil.md).

## 1. Visual and continuity (unpowered, ARM off)
- [ ] Parts and polarity match [netlist.md](heater_board/netlist.md): Q2, D2, D3, C1, LEDs, TF1 insulation.
- [ ] 12V, 5V, 3V3 each not shorted to GND.
- [ ] TF1 continuity: under 0.1 ohm. Insulated from plate and resistor bodies (over 1 Mohm).
- [ ] J2.1 to J2.2 (chain connected, Q1 off): 19 to 21 ohm. Record: ____
- [ ] Resistor bodies to plate or GND: open.
- [ ] S1 off: both poles open. S1 on: both closed.
- [ ] S2 closed at room temperature.
- [ ] GATE to GND about 10 k; GPIO5 net to GND about 10 k.

## 2. First power (no ESP32, heater chain disconnected at J2)
- [ ] PSU 12.0 V, limit 0.2 A. Current under 50 mA, D4 lit, nothing warm.
- [ ] Before connecting loads or ESP32 (JP1 off): buck output 5.00 V +/- 0.1 V.
- [ ] Reverse the PSU leads briefly: about zero current, 12V rail stays near 0 V. Restore.

## 3. Gate off at boot
- [ ] Power off. Remove JP1, plug in the ESP32 on USB, flash as in `firmware/README.md`.
- [ ] PSU on (limit 0.2 A), ARM off. Scope GATE (TP2) through reset, a flash cycle and boot: stays at 0 V.
- [ ] Repeat with ARM on: still 0 V (no command).

## 4. ARM and over-temperature interlock (J2 still disconnected)
To drive U1 without the heater, temporarily unplug the GPIO5 wire and connect TP1 to 3V3 through 1 k.

| ARM | S2 | TP1 | Expected GATE / D7 | Result |
|---|---|---|---|---|
| off | closed | high | 0 V / dark | |
| on | closed | open | 0 V / dark | |
| on | open (unplug J4) | high | 0 V / dark | |
| on | closed | high | 3.3 V / lit | |
| off again | closed | high | 0 V / dark | |

- [ ] D6 lit only with ARM on. J7.GPIO6 reads 3.3 V with ARM on, 0 V off; housekeeping `arm_switch` agrees.
- [ ] Remove the 1 k link and restore GPIO5.

## 5. INA226 and 5 V loads
- [ ] Node boots with no self-test failure (a missing INA226 gives SURVIVAL).
- [ ] With R17/R18 fitted: DMM in series with J6 against `hw.power.bus_5v`, about 0.41 A.
- [ ] Set `cal_gain` = DMM current / reported current in `config/hw/node1.yaml`. Record: ____
- [ ] Bus voltage reported within 1 % of the DMM.

## 6. DS18B20 enumeration and ROM codes
- [ ] Connect one probe at a time (or warm one by hand); read the `rom: "28..."` line on the serial log.
- [ ] Write each code to its node in `config/hw/node1.yaml`; delete entries for nodes without a probe
      (`panel_pz` must stay). Label each cable.
- [ ] Set `heater.supply_v: 12.0`, `heater.resistance_ohm:` (step 1 reading + 0.3), then
      `python3 firmware/tools/gen_hw_config.py`, rebuild, flash. **Do not skip this.**
- [ ] All probes report at 1 Hz. After 30 min unpowered heater, note each offset from the mean: ____
- [ ] Leave the rig quiet for 10 min and check for `PLAUS_STUCK` events (see open item 3 in the board README).

## 7. First heater test (person present)
- [ ] R1/R2 bolted to the plate with paste, TF1 and S2 fitted, J2 connected. PSU limit 1.5 A.
- [ ] Ground running (`ZVEZDA_SOURCE=hw`), node NOMINAL, ARM on.
- [ ] `POST /api/tc` with `{"command": "HEATER_ENABLE", "args": {"on": true}, "step": "arm"}`, then the
      same body with `"step": "execute"` within 10 s. This commands 1.0 W.
- [ ] GPIO5: 1 kHz, about 14 % duty. D5 and D7 lit dimly.
- [ ] `hw.power.heater_1` 1.0 W +/- 0.1 W; DMM average current x 12 V agrees. Then set `cal_gain` for
      this monitor, and correct `resistance_ohm` if power differs from the command.
- [ ] Open ARM: current stops at once. Close ARM: **heating does not resume**.
- [ ] Run 10 min at 1 W, then `SET_LOAD` `{"group": "heater_1", "power_w": 5}` (arm, execute). Touch
      nothing hot; `panel_pz` should rise a few degrees. Stop above 50 C.
- [ ] Send `HEATER_ENABLE {"on": false}` (arm, execute if asked) and confirm 0 W.

## 8. Supervisor red limit (hot air)
Heater at 1 W, ARM on. **Keep the hot air off TF1** (shield it); S2 may open, which is harmless.

- [ ] Warm only the `panel_pz` probe past 80 C: yellow event, heater stays on.
- [ ] Past 90 C: `FDIR_*` event, mode SAFE, gate to 0 V. Time from the first reading above 90 C to gate
      off: ____ (ZV-FDIR-001: under 1 s). Keep below 105 C (critical, SURVIVAL).
- [ ] Repeat with the host disconnected (step 9) watching GATE and the LEDs.
- [ ] Cool, then `MODE_RECOVER`.

## 9. Host disconnect to SAFE
The ESP32 must be powered independently of the host (JP1 fitted, **USB unplugged**).

- [ ] Heating at 1 W. Stop the ground process (or disconnect the host's network). Within about 5 s the
      gate is at 0 V and D5 dark. Time: ____ (ZV-FDIR-002).
- [ ] Reconnect: mode reads SAFE, heater stays off until `MODE_RECOVER` and a new command.
- [ ] `bus_5v` stays at 2.0 W commanded in SAFE (not switchable); there must be **no** `bus_5v`
      `FDIR_OVERCURRENT`. Record it if one appears.

## 10. Calibration run
Full procedure and the meaning of each fitted parameter: `docs/calibration.md`.

- [ ] Note room temperature and drafts; keep the rig still and uncovered. Start from a cold soak
      (heater off for at least 1 h, every probe within 0.3 C of room).
- [ ] Start the ground segment with `ZVEZDA_SOURCE=hw`, so a fresh recording starts
      (`recordings/tmp/<run_id>.mcap`, unless `ZVEZDA_RECORD=0`).
- [ ] Person present, ARM on. From `core/`, run the designed excitation through the ground TC path:
      `python -m zvezda.calib run --profile ../config/calib/excitation_lab_rig.yaml --source api --url http://127.0.0.1:8000`
      (17 commands, about 79 min, never above 5 W). Repeat once more after a new cold soak, for hold-out.
- [ ] Fit and review: `python -m zvezda.calib fit --fit <run-1>.mcap --holdout <run-2>.mcap ...`
      (see `docs/calibration.md` for all options). Check the report's warnings before committing the
      overlay `config/calib/lab_rig.<label>.yaml`.
- [ ] Copy both MCAP files somewhere permanent with a note of supply voltage, measured resistance,
      probe positions and offsets.
- [ ] Optional: TVAC-lite, `python -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --source api --url http://127.0.0.1:8000`.
