# Hardware (Stage 2)

The first real hardware: one ESP32-S3 thermal node, a heater/load board, DS18B20 probes and two INA226
monitors. **Designed and simulated only; not built.** No KiCad schematic or PCB exists yet.

| Document | Contents |
|---|---|
| [Board specification](../hardware/heater_board/README.md) | block diagram, interlock, values and calculations, SPICE results, open items |
| [Netlist](../hardware/heater_board/netlist.md) | every net, pin to pin; off-board wiring |
| [BOM](../hardware/heater_board/bom.csv) | parts, example part numbers, price class |
| [SPICE decks](../hardware/heater_board/spice/) | run with `python3 hardware/heater_board/spice/run.py` |
| [Bring-up checklist](../hardware/bringup.md) | build checks, interlock and FDIR tests, calibration run |
| [Firmware](../firmware/README.md) | GPIOs, flashing, probe ROM codes |
| [Hardware in the loop](hil.md) | broker, topics, telecommands |
| [Safety](safety.md) | project safety rules |

## At a glance
12 V supply, 2 x 10 ohm in series (about 7 W full scale, 5 W software clamp), AO3400A low-side switch,
gate = PWM AND ARM AND not-over-temperature in a 74LVC1G11, ARM also breaks the heater supply, 102 C
one-shot thermal fuse in series, 80 C bimetal in the gate logic, 0.1 ohm shunts.

## Safety rules
1. Never leave the rig powered unattended.
2. Current-limited supply (1.5 A) and both fuses fitted. Never bypass or up-rate a fuse.
3. TF1 is mandatory. If it opens, find the cause before replacing it; never link it out.
4. Never bypass the ARM switch or the bimetal outside the unpowered-heater test in bring-up step 4.
5. ARM off and supply off before touching wiring. ARM is the quick stop.
6. Do not rely on software for protection, and do not treat the logic gate as protection against a
   shorted MOSFET.
7. Set `supply_v` and `resistance_ohm` to the real hardware before the first heater command.
8. No LiPo on the rig. Keep the plate uncovered and clear of flammable material.

This is a lab test rig, not flight hardware.
