# Netlist, heater / load board

Connection list for drawing the schematic. **No KiCad files exist yet.** Values and part numbers are in
[bom.csv](bom.csv). Pin numbers must be checked against the datasheet of the part actually bought,
module pin names especially.

Pin conventions: MOSFETs G/D/S; diodes A (anode) / K (cathode); two-terminal parts 1/2.
U1 74LVC1G11 (SOT-23-6): 1 A, 2 GND, 3 B, 4 Y, 5 VCC, 6 C.
S1 DPDT: pole A = A_COM, A_ON; pole B = B_COM, B_ON (the OFF throws are not connected).
U2, U3 are INA226 breakout modules: VCC, GND, SDA, SCL, A0, A1, ALERT, IN+, IN-, VBUS.

## Nets

| Net | Pins |
|---|---|
| VIN_RAW | J1.1, F1.1 |
| VIN_F | F1.2, Q2.D |
| 12V | Q2.S, D2.K, C1.+, C2.1, U4.IN+, F2.1, R15.1 |
| 12V_HF | F2.2, S1.A_COM |
| HTR_SW | S1.A_ON, U3.IN+, R14.1 |
| HTR_P | U3.IN-, U3.VBUS, D3.K, J2.1 |
| HTR_A | TF1.2, R1.1 (on plate), J2.3, R13.1 |
| HTR_M (on plate) | R1.2, R2.1 |
| DRAIN | R2.2, J2.2, Q1.D, D3.A, D5.K, TP3 |
| GATE | R6.2, R7.1, Q1.G, TP2 |
| AND_Y | U1.4, R6.1, R12.1 |
| PWM | J7.GPIO5, U1.1, R3.1, TP1 |
| ARM_SW | S1.B_ON, U1.3, R4.1, R8.1, TP4 |
| ARM_SENSE | R8.2, J7.GPIO6 |
| OT_OK | J4.2, U1.6, R5.1, TP5 |
| 3V3 | J7.3V3, U1.5, C3.1, S1.B_COM, J4.1, U2.VCC, U3.VCC, U3.A0, R9.1, R10.1, R11.1, R16.1, J5.1 |
| SDA | J7.GPIO8, U2.SDA, U3.SDA, R9.2 |
| SCL | J7.GPIO9, U2.SCL, U3.SCL, R10.2 |
| DQ | J7.GPIO4, R11.2, J5.2 |
| 5V | U4.OUT+, C4.1, U2.IN+, JP1.1, J8.1 |
| 5V_ESP | JP1.2, J7.5V |
| 5V_LOAD | U2.IN-, U2.VBUS, J6.1 |
| LED_D4 | R15.2, D4.A |
| LED_D5 | R13.2, D5.A |
| LED_D6 | R14.2, D6.A |
| LED_D7 | R12.2, D7.A |
| LED_D8 | R16.2, D8.A |
| GND (star at J1.2) | J1.2, Q2.G, D2.A, C1.-, C2.2, C3.2, C4.2, U4.IN-, U4.OUT-, Q1.S, R3.2, R4.2, R5.2, R7.2, D4.K, D6.K, D7.K, D8.K, U1.2, U2.GND, U2.A0, U2.A1, U3.GND, U3.A1, J5.3, J6.2, J7.GND, J8.2 |

J2 is a 3-way terminal: 1 HTR_P, 2 DRAIN, 3 HTR_A (a sense wire back from the plate for D5).
TF1.1 is on HTR_P; TF1, R1, R2 and the HTR_M joint are on the plate.

Not connected: U2.ALERT, U3.ALERT, J7.GPIO7 (sync, reserved), S1 OFF throws.

## Off-board wiring

| From | To |
|---|---|
| J2.1 (HTR_P) | TF1.1 |
| TF1.2 | R1.1, plus sense wire back to J2.3 |
| R1.2 | R2.1 |
| R2.2 | J2.2 (DRAIN) |
| J3 (6-way) | S1: A_COM, A_ON, B_COM, B_ON |
| J4.1, J4.2 | bimetal S2 (two terminals, either way round) |
| J5 | every DS18B20: pin 1 GND, pin 2 DQ, pin 3 VDD |
| J6 | R17 and R18 in parallel |
| J8 (optional loads) | R19 and R20 in parallel |

## Board notes

- Q2 (P-channel) has the drain at the input and the source at the load: the body diode conducts first,
  then Vgs = -12 V turns it on. Check the chosen part is rated +/-20 V Vgs.
- D3 cathode goes to HTR_P, after the shunt, so the freewheel current does not pass through it.
- D2 sits after Q2.
- Heater path (F2, S1 pole A, shunt, J2, Q1, star): 1 mm or wider tracks.
- R6, R7 and Q1 close together; C3 at U1.5.
- Remove JP1 whenever the ESP32 is powered from USB.
- INA226 modules differ: some tie VBUS to IN+ or IN-, some bring it out. Make it match the table, and
  check the address solder jumpers. Module I2C pull-ups in parallel with R9/R10 are acceptable.
