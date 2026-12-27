# Heater / load board (Stage 2)

Heater_1 ("sun simulator", node `panel_pz`), the metered 5 V rail, the hardware interlock and the sensor
wiring for the ESP32-S3 node `node1`. GPIOs follow `config/hw/node1.yaml` and `firmware/README.md`.

**Status: paper design.** Nothing has been built or measured. The SPICE results below are simulations.
There is **no KiCad schematic or PCB yet**: both still have to be drawn from [netlist.md](netlist.md).
Parts are listed in [bom.csv](bom.csv); the build and test procedure is [../bringup.md](../bringup.md).

> **Before powering the heater:** `config/hw/node1.yaml` still says `supply_v: 7.4`,
> `resistance_ohm: 10.0`. This board is 12 V into 20 ohm. Set `supply_v: 12.0` and the measured
> effective resistance (about 20.3), then regenerate and reflash (see "Duty and watts").

## Block diagram

```mermaid
flowchart LR
  PSU["12 V bench PSU<br/>limit 1.5 A"] --> F1["F1 2 A T"] --> RP["Q2 reverse polarity<br/>D2 TVS"]
  RP --> BUCK["U4 buck 5 V"]
  RP --> F2["F2 1 A F"] --> S1A["S1 ARM pole A"] --> SH2["INA226 0x41<br/>0.1 ohm"]
  SH2 --> TF["TF1 thermal fuse<br/>102 C"] --> R["R1 + R2<br/>2 x 10 ohm"] --> Q1["Q1 AO3400A<br/>low side"] --> GND
  BUCK --> SH1["INA226 0x40<br/>0.1 ohm"] --> L5["bus_5v dummy loads"]
  BUCK --> ESP["ESP32-S3"]
  ESP -- "GPIO5 PWM 1 kHz" --> AND["U1 74LVC1G11<br/>3-input AND"]
  S1B["S1 ARM pole B"] --> AND
  S1B -- GPIO6 --> ESP
  OT["S2 bimetal 80 C, NC"] --> AND
  AND -- "150 ohm, 10 k pull-down" --> Q1
  ESP -- "GPIO8/9 I2C" --- SH1 & SH2
  ESP -- "GPIO4 1-Wire" --- DS["DS18B20 probes"]
```

## Functional specification

### Power input
12.0 V from a current-limited bench supply (limit 1.5 A), through F1, a P-MOSFET reverse-polarity
switch (Q2) and a TVS (D2, 13 V stand-off; it conducts and loads the supply if it is set well above
14 V). The supply limit is the first protection against a short; the fuses protect the wiring if a
larger supply is connected by mistake.

### Heater channel
R1 and R2 (10 ohm, 10 W, aluminium-clad) are in **series** (20 ohm) and bolted to the heated plate
with thermal paste. Q1 switches the low side. D3 across the chain catches the wiring inductance.

Series, not parallel: two 10 ohm in parallel would draw 28.8 W (14.4 W per 10 W part). In series each
resistor takes 3.6 W at 100 % duty, so a shorted MOSFET or a wrong duty does not overload them.

There is one channel. A second heater would need another GPIO, load group and firmware support.

### Hardware interlock

```
GATE = PWM (GPIO5)  AND  ARM (S1 pole B)  AND  OT_OK (bimetal S2 closed = not over temperature)
```

| Failure or state | Result |
|---|---|
| ESP32 in boot, reset or flashing (GPIO5 floating) | R3 holds the input low: off |
| ARM open, or ARM wire broken | R4 holds the input low: off; pole A also removes heater 12 V |
| Plate/resistor above about 80 C, or bimetal wire broken | R5 holds the input low: off |
| 3V3 missing | U1 unpowered, R7 holds the gate low: off |
| **Q1 shorted** | The logic cannot help. Opening ARM (pole A) removes power; TF1 is the last line |
| U1 output stuck high | Heater on while ARM is closed. Opening ARM removes power; TF1 |

Software has no path that bypasses S1 or S2. Firmware additionally zeroes the command when ARM is off
and, if a probe on `panel_pz` fails, gates the heater.

### Over-temperature layers

| Layer | Acts at | Type | Depends on |
|---|---|---|---|
| Supervisor yellow / red on the `panel_pz` probe | 80 / 90 C (`limit_c` 90, margin 10) | software, latched in SAFE | ESP32, probe |
| S2 bimetal KSD9700, normally closed, on R2's body | 80 C +/- 5, resets when cooler | gate logic | U1, Q1 working |
| TF1 one-shot thermal fuse, against R1's body and the plate | 102 C rated | opens heater current | nothing |

S2 sits below the software red limit, so a runaway stops reversibly before anything latches. TF1 is
above the 90 C red limit (functioning tolerance typically +0/-6 C, so 96 to 102 C) and below the
`panel_pz` critical level of 105 C. Its **holding temperature** (the highest it survives indefinitely,
often about 25 to 30 C below the rating) must be checked against the plate's normal temperature.

Expected plate temperature from the *uncalibrated* `lab_rig.yaml` twin (22 C room): 26.6 C at 5 W and
28.6 C at 7.2 W. So neither S2 nor TF1 should act on a healthy rig. They cover a covered or enclosed
rig, or a resistor that has come off the plate. For that reason each sits on a resistor body. Whether
they trip for a detached resistor has not been tested.

TF1's metal case is usually connected to one lead: insulate it from the resistor and plate with one
layer of Kapton. Crimp its leads, or heat-sink them while soldering, so soldering does not open it.

### Power monitors

| Monitor | Address | Position | VBUS |
|---|---|---|---|
| U2 `bus_5v` | 0x40 (A0 = A1 = GND) | buck output to 5 V loads | load side of shunt |
| U3 `heater_1` | 0x41 (A0 = VS, A1 = GND) | after S1 pole A, before TF1 | supply side of the MOSFET |

Both use 0.1 ohm (the usual `R100` module), matching `node1.yaml`. SDA/SCL are GPIO8/9 with 4.7 k
pull-ups. U3 reads 0 V when ARM is open.

### Temperature probes (1-Wire)
DS18B20 on GPIO4, 4.7 k pull-up to 3V3, **powered mode** (three wires, VDD to 3V3).

- Wire as one trunk with short drops (daisy chain), not a star: star branches cause reflections and
  missed presence pulses. Keep each drop under about 10 cm and the total under about 5 m.
- TO-92 parts: flat face on the surface, a dab of thermal compound or thermal epoxy, Kapton tape over
  it, and strain relief on the cable. Keep epoxy off the leads' connector end; epoxied probes are
  hard to reuse. Stainless probe capsules respond slowly and are a poor fit for the boards.
- The `panel_pz` probe is mandatory. Put it on the plate between R1 and R2, not on a resistor.
- Absolute accuracy is about +/-0.5 C, a third of the ZV-TH-001 budget: record per-probe offsets with
  the whole rig at room temperature.
- Buy from a reputable distributor; clone DS18B20s are common.

### Connectors and LEDs

| Ref | Use |
|---|---|
| J1 | 12 V input, 2-pin screw terminal |
| J2 | heater chain on the plate (HTR_P, DRAIN), 2-pin screw terminal, 0.5 mm2 wire |
| J3 | ARM switch S1 (DPDT), 6-pin |
| J4 | bimetal S2, 2-pin |
| J5 | 1-Wire trunk: 3V3, DQ, GND |
| J6 | 5 V loads, 2-pin |
| J7 | ESP32-S3 dev board headers |

LEDs: D4 12 V present, D6 heater rail live (ARM closed, F2 good), D7 gate being driven (brightness
follows duty), D5 current path through TF1/R1/R2 to Q1 (on while Q1 conducts), D8 3V3.
D7 lit with D5 dark means an open heater path (TF1 blown, wire off).

## Component values

### Duty and watts
`P = D * V^2 / R`. At 12 V and 20 ohm, full scale is 7.2 W. Series resistance outside R1+R2 (fuse,
shunt, wiring, MOSFET, about 0.3 ohm) lowers heater power to about `D * 6.97 W`.

| Command | Duty (R = 20.3) | Note |
|---|---|---|
| 1.0 W (`HEATER_ENABLE`) | 0.141 | |
| 2.5 W | 0.353 | |
| 5.0 W (`max_w` clamp) | 0.705 | |
| 7.09 W | 1.000 | only with a fault |

10-bit PWM gives 7 mW steps. With 5 % resistors full scale lies between about 6.6 and 7.3 W; +/-1 % on
the supply adds +/-2 %. So measure: set `resistance_ohm = V_set^2 / P_at_100%`, where P is derived from
a low-duty INA226 or DMM reading (`P / D`). `V_set` is the value written in `supply_v`.

**If the YAML is left at 7.4 V / 10 ohm** on this hardware, the node computes full scale as 5.48 W and
delivers about 1.27 times each command (6.4 W at a 5 W command), which the 0.5 W overcurrent check
should catch by sending the rig to SAFE. `config/hw/virtual_rig.yaml` (`rails_v.heater_1: 7.4`) should
be changed to match.

### MOSFET Q1: AO3400A (30 V, SOT-23)
Datasheet (AOS): Vgs(th) 0.65 / 1.05 / 1.45 V; Rds(on) max 48 mohm at Vgs = 2.5 V; Qg 6 nC at 4.5 V.
It is specified below the 3.3 V drive, unlike parts such as IRLZ44N that are only specified from 4 V.
Use the AOS part; some clones have higher Rds(on).

- Conduction at 100 % duty: `0.59 A^2 * 48 mohm = 17 mW`; junction rise at 125 K/W is about 2 K.
- Switching at 1 kHz adds well under 1 mW. Simulated total 7 to 9 mW at 71 % duty.
- Vds: 12 V rail against a 30 V rating; D3 keeps the turn-off peak at about 12.3 V.

### Gate network
- R6 = 150 ohm: peak `3.3 / (25 + 150) = 19 mA` (simulated 18.4 mA), within the 74LVC output's
  24 mA; with D7 (about 1 mA) still within it. Edges are about 0.1 us, 0.01 % of the PWM period.
- R7 = 10 k gate pull-down; R3 = 10 k on GPIO5.
- R4, R5 = 1 k: 3.3 mA through the switch contacts, enough to keep them clean and to resist pick-up.
- R8 = 1 k in series with GPIO6.

### Fuses
| Fuse | Normal current | Rating | Note |
|---|---|---|---|
| F1 | about 0.85 A peak (1.15 A with optional loads) | 2 A time-lag | rides through capacitor inrush |
| F2 | 0.59 A peak | 1 A fast | 59 % of rating |

With the supply limited to 1.5 A, a short will usually be current-limited rather than blow a fuse.

### Shunts
0.1 ohm, 1 %, at least 0.25 W (module parts are usually 1 W or more): 35 mW at the heater peak, 0.23 W
if the supply limit (1.5 A) flows.

### INA226 scaling (0.1 ohm)

| Quantity | Value |
|---|---|
| Shunt range / LSB | +/-81.92 mV / 2.5 uV, so 0.819 A full scale and 25 uA |
| Bus LSB | 1.25 mV |
| Current_LSB (chosen) | 25 uA |
| `CAL = 0.00512 / (Current_LSB * R_shunt)` | 2048 (0x0800) |
| Power LSB = 25 * Current_LSB | 625 uW |

The firmware computes current from the shunt register directly (`ina226.c`), so it does not write CAL.
Its configuration 0x4727 is 64 averages of 1.1 ms conversions, one result per about 140 ms.

### 5 V loads
`lab_rig.yaml` gives `bus_5v` a nominal 2.0 W (60 % FPGA, 40 % radio). Stand-ins: R17 22 ohm (1.14 W,
on the FPGA position) and R18 27 ohm (0.93 W, radio position), total 2.06 W, 0.41 A. Optional,
unmetered, taken before the shunt: R19 18 ohm (1.39 W, `payload`, nominal 1.5 W) and R20 33 ohm
(0.76 W, MCU position, `bus_3v3` nominal 0.8 W). All 5 W parts. The twin applies those nominal loads
whether or not the resistors exist, so fit R19/R20 or expect residuals on those nodes.

**Known conflict:** this board cannot switch the 5 V loads, but the supervisor's SAFE mode caps
`bus_5v` at 1.0 W. See "Open items".

### Grounding
One star point at J1 negative. Run Q1's source to it with its own wire so heater current does not flow
through ESP32, INA226 or 1-Wire ground.

## SPICE (`spice/`)

```sh
python3 hardware/heater_board/spice/run.py   # needs ngspice, numpy, matplotlib
```

| Deck | Result (simulated) | Output in `spice/results/` |
|---|---|---|
| `mosfet_switch.cir` | turn-on/off 88/144 ns (typical), 123/128 ns (worst corner); Vds peak 12.3 V with D3, 25.9 V without; gate peak 18.4 mA; MOSFET 7 to 9 mW; load 4.81 W at D = 0.694, up to 3.7 % below `D * 7.2` | `mosfet_switch.txt`, `mosfet_edges.png`, `duty_to_watts.png` |
| `interlock.cir` | 13 of 13 cases: the gate switches only with PWM, ARM and OT_OK all present; off for GPIO high-Z, broken ARM or bimetal wire, open bimetal, no 3V3 | `interlock.txt`, `interlock.png` |
| `shunt.cir` + calculation | heater peak 59.1 mV (72 % of range), bus_5v 41.3 mV (50 %); saturates above 0.82 A; PWM averaging error at most 1.02 % of peak (0.07 W) for conversion times of 0.99 to 1.21 ms | `shunt.txt`, `shunt.png` |

Limits of these models: the MOSFET is a hand-fitted VDMOS, not a vendor model (gate charge matched to
about 6 nC); the AND gate is behavioural, so the interlock deck checks the wiring logic and pull-downs,
not the IC; wiring inductance (1 uH plus 2 uH per resistor) is assumed; the averaging figure treats each
ADC conversion as an ideal integrator. Without D3 the margin to 30 V is small and depends on that
assumed inductance, so fit D3.

## Open items

1. **Heater supply mismatch** (above): `node1.yaml` and `virtual_rig.yaml` say 7.4 V.
2. **SAFE mode versus the 5 V loads.** Run against the Python supervisor with `lab_rig.yaml`: after host
   loss it commands `bus_5v` to 1.0 W; with 2.06 W still measured it raises `FDIR_OVERCURRENT` 2 s later
   and sheds `bus_5v` to 0 W. The C port was not run. Options: a load switch on `bus_5v` with a new GPIO
   (firmware change), or a config change to the SAFE cap. Shrinking the load to under 1.5 W avoids the
   trip but leaves a standing power residual against the 2.0 W nominal.
3. **Stuck-sensor false alarms.** `stuck_s: 30`, `stuck_eps_c: 0` with 0.0625 C resolution: on a quiet
   bench a good DS18B20 may repeat one value for 30 s, which would isolate it (and `panel_pz` isolation
   sheds the heater). Check on real probes during bring-up.
4. `virtual_rig.yaml` models a 110 C thermal fuse; this design uses 102 C.
5. Plate mass: the twin gives `panel_pz` 150 J/K, about a 200 x 200 x 1.5 mm aluminium plate. A 4 mm
   plate is about 390 J/K. Calibration will fit it, but the uncalibrated twin would be off.
6. Battery emulator (series resistor, electronic load) from plan section 14 is not part of this board.
7. Thermal fuse and bimetal part numbers and DC ratings need checking against the datasheets bought.
