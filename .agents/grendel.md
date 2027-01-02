# Grendel (GHOUL board revision)

Last updated: 2027-01-02. Project: `Hardware/Grendel/Grendel/` (KiCad 10).

Status: the schematic was updated for 2S, and the PCB was updated from it, on 2027-01-02. Parts are
unplaced (new ones are in rows below the rest) and there are no tracks, zones or outline. The values are
calculated from datasheets, not bench tested.

## Decided
- 2S battery (about 6.0-8.4 V), charged off the board.
- Cutdown load: nichrome wire, approximately 1 ohm.
- Servo: FS90MG-class 9 g analog servo, 4.8-6 V.
- Keep the battery temperature probes and the servo connection. No accelerometer.
- Leave the J10 heaters alone for now; they have been used on 2S before.
- Board heater: copy the Terminator T1100 circuit, but keep it off until firmware arms it.
- Reverse-polarity protection on the battery input.
- PCB: 4 layers, JLCPCB stackup JLC04161H-7628 (1.6 mm, 1 oz outer, 0.5 oz inner), set in the board file.
  F.Cu 0.035 / prepreg 0.2104 (Er 4.4) / In1 0.0152 / core 1.065 (Er 4.6) / In2 0.0152 / prepreg 0.2104 / B.Cu 0.035 mm.
  Source: https://jlcpcb.com/impedance. Select this stackup when ordering.
- Bucks U5, U6, U11: TPS564252 (light-load power saving). TPS564255 and TPS564257 are drop-in alternatives.
- Reference text: 0.5 x 0.5 mm (0.125 mm stroke) on small parts, 1.0 mm on large ones, upright, outside every
  courtyard. The board's minimum text height is 0.5 mm to allow this. JLCPCB publishes a 1.0 mm / 0.15 mm
  minimum, but Terminator T1100 uses 0.5 mm too. Recheck the text after placement.

## Drawn on 2027-01-02
### Power sheet
- Removed the 1S charger: U7, U9, D2, C19, C23, R13, R16, R19, R23.
- Q1 (DMP3013SFV P-MOSFET, gate to GND through R38 100k) is the battery reverse-polarity protection.
  `VBAT_IN` is the connector side; `+BATT` is the protected side.
- BT1 is an XT30. KiCad's footprint has **pin 1 = negative, pin 2 = positive**.
- U4 enable divider R14 100k / R17 25.5k: on near 6.0 V, off near 4.3 V. This does not protect
  the cells; use a protected pack.
- U11 (TPS56425x) makes +5V for the servo: R30 220k, R31 30k, L5 4.7 uH, C27-C31. Enabled by SERVO_EN.
- USB (U8, U10) still powers the 3.3 V logic only.

### Cutdown sheet
- U5/U6 output about 3.6 V (R11/R15 49.9k). Output caps 22 uF, input caps 10 uF + 100 nF.
- PG pull-ups R7/R8 removed; PG is unconnected. EN pulldowns R27/R28 added.
- L2/L3 use the XAL5030 footprint.

### Main sheet
- Board heater, as on T1100: +3V3 -> R5 (5 ohm) -> `R_HEAT` copper trace -> Q4 (PJA3432) -> GND.
  Q4's gate is `TEMP_ALERT` (U3 TMP1075 ALERT). Unlike T1100, its pull-up R26 is fed from `HEATER_ARM`
  (PA2), and R34 (100k) pulls the gate low, so the heater is off until PA2 is driven high.
  R5 is 2512 here (0603 on T1100): about 0.8 W in R5 and 0.5 W in the trace, calculated.
- Gate pulldowns R32, R33 on Q3, Q5. J15 servo, J16 temperature probes, battery sense R36/R37/C33.
- Capacitor voltage ratings are in a hidden "Voltage" field on the changed capacitors.

| Net | LoRa-E5 pin | Use |
|---|---|---|
| SERVO_PWM | PA3 (TIM2_CH4) | J15 pin 1 (pin 2 +5V, pin 3 GND) |
| HEATER_ARM | PA2 | high = U3 may switch the board heater; low or floating = off (not on J8) |
| SERVO_EN | PB14 | U11 enable, active high |
| VBAT_SENSE | PA15 (ADC_IN11) | battery / 3 |
| TEMP_1W | PA0 | J16 pin 2 (pin 1 GND, pin 3 +3V3) |
| PB13_ADC | PB13 (ADC_IN0) | spare |

The others are also on J8 for test access. Don't drive them from J8 while the board uses them.

## Open
- Heater trace layout: T1100 uses 307 mm x 0.1 mm on an inner layer (about 3.5 ohm), in series between
  R5 and Q4. Grendel's inner copper is the same 0.0152 mm, so the same trace gives the same resistance.
  The board's minimum track width is 0.2 mm; `Grendel.kicad_dru` allows 0.1 mm on net `/R_HEAT` only, so
  update that rule if the net is renamed.
  JLCPCB lists 0.25 mm same-net spacing (check the serpentine). DRC cannot check the trace length.

## Constraints
- TPS56425x: 3-17 V in, 4 A, FB 0.6 V. EN and PG are 6 V absolute maximum, so never tie EN
  to the battery.
- Cutdown bucks have a 1.6 ms soft start: use plain on/off, not the PWM ramp in
  `Code/GhoulCode/GhoulCode.ino`. That firmware targets the old Teensy board.
- Heater firmware order: write U3's limits over I2C (T1100 uses THIGH -10 C, TLOW -15 C), read them back, then
  drive HEATER_ARM high. U3 powers up with 75/80 C limits, so arming first would turn the heater on.
  Do not arm on USB power alone: the heater draws about 0.4 A and U10 is rated 300 mA.
- `TEMP_ALERT` (U3) does not reach the MCU; poll over I2C.

## Repo issues
- `Hardware/libraries/kicad-lib` is a submodule (UMDBPP/kicad-lib). It has the TPS56425x symbol, U3's WSON-8
  footprint and corrected LM66200 pin types (https://github.com/UMDBPP/kicad-lib/pull/1, merged 2027-01-02).
  After pulling, run `git submodule update --init`.
- Don't run Update Symbols from Library on U10: the library symbol has the ST pin on the other side, which breaks
  its connection to R24, and its footprint link has no library name. U10's pin types already match the library.
- U3 has open vias under its solder paste: order the board with filled or plugged vias.
- Grendel's `fp-lib-table` uses absolute paths and has a duplicate, broken `GHOUL` entry.
  Prefer `${KIPRJMOD}` paths.
- U3/U4 footprints have 0.20-0.25 mm holes; the board minimum is set to 0.3 mm.

## Checking work
`kicad-cli` is at `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli` on macOS.
Run `sch erc` and `pcb drc --schematic-parity` from the project folder, with `-o` pointing
outside the repo. Close the project in KiCad before editing its files.
