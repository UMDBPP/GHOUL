# Grendel (GHOUL board revision)

Last updated: 2027-01-02. Project: `Hardware/Grendel/Grendel/` (KiCad 10).

Status: the schematic was updated for 2S on 2027-01-02 (the changes under "Drawn"). The PCB has
**not** been updated from it, and has no tracks, zones or outline. The values are calculated
from datasheets, not bench tested.

## Decided
- 2S battery (about 6.0-8.4 V), charged off the board.
- Cutdown load: nichrome wire, approximately 1 ohm.
- Servo: FS90MG-class 9 g analog servo, 4.8-6 V.
- Keep the battery temperature probes and the servo connection. No accelerometer.
- Leave the J10 heaters alone for now; they have been used on 2S before.

## Drawn on 2027-01-02
### Power sheet
- Removed the 1S charger: U7, U9, D2, C19, C23, R13, R16, R19, R23.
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
- Gate pulldowns R32-R34 on Q3, Q5, Q4. J15 servo, J16 temperature probes, battery sense R36/R37/C33.
- Capacitor voltage ratings are in a hidden "Voltage" field on the changed capacitors.

| Net | LoRa-E5 pin | Use |
|---|---|---|
| SERVO_PWM | PA3 (TIM2_CH4) | J15 pin 1 (pin 2 +5V, pin 3 GND) |
| SERVO_EN | PB14 | U11 enable, active high |
| VBAT_SENSE | PA15 (ADC_IN11) | battery / 3 |
| TEMP_1W | PA0 | J16 pin 2 (pin 1 GND, pin 3 +3V3) |
| PB13_ADC | PB13 (ADC_IN0) | spare |

All five are also on J8 for test access. Don't drive them from J8 while the board uses them.

## Open
- R5 (5 ohm, 0603, across 3.3 V) dissipates about 2.2 W and is unchanged. Needs a target heater power.
- TPS56425x variant (TPS564252, 255 or 257) is not chosen; they differ in light-load mode.
- No reverse-polarity protection on the battery input.

## Constraints
- TPS56425x: 3-17 V in, 4 A, FB 0.6 V. EN and PG are 6 V absolute maximum, so never tie EN
  to the battery.
- Cutdown bucks have a 1.6 ms soft start: use plain on/off, not the PWM ramp in
  `Code/GhoulCode/GhoulCode.ino`. That firmware targets the old Teensy board.
- `TEMP_ALERT` (U3) does not reach the MCU; poll over I2C.

## Repo issues
- `Hardware/libraries/kicad-lib` is a submodule (UMDBPP/kicad-lib). The TPS56425x symbol, U3's
  WSON-8 footprint and corrected LM66200 pin types are in https://github.com/UMDBPP/kicad-lib/pull/1
  (open as of 2027-01-02). Until it merges and the submodule is updated here, fresh clones lack them.
- After that, run Update Symbols from Library on U5, U6 and U11, without updating Value fields.
- Grendel's `fp-lib-table` uses absolute paths and has a duplicate, broken `GHOUL` entry.
  Prefer `${KIPRJMOD}` paths.
- J3 and J4 are on the PCB but not in the schematic.
- U3/U4 footprints have 0.20-0.25 mm holes; the board minimum is set to 0.3 mm.

## Checking work
`kicad-cli` is at `/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli` on macOS.
Run `sch erc` and `pcb drc --schematic-parity` from the project folder, with `-o` pointing
outside the repo. Close the project in KiCad before editing its files.
