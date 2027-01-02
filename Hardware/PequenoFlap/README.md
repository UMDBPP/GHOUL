# PequenoFlap

Flap for GHOUL, made as a blank PCB. KiCad 10 project.

Last updated: 2027-01-02.

## Board
- Outline from `JJK_PequenoFlap_DXF_mm_units.dxf`: 57.25 x 53.60 mm, with three R31.00 arcs.
- The grid and drill origins are at the DXF origin, which is the centre of the arcs.
- Thickness is set to 1.6 mm. This is an assumption copied from Grendel; the DXF and drawing don't give one.
- No copper or holes. The only silkscreen is the serial number block on the front.
- **Front:** solder mask. **Back:** no solder mask, so the bare FR4 is exposed for gluing.

The 3D-printed press-fit legs are glued to the **back**.

## Ordering
- Tell the board house that the bare back is intentional: "No solder mask on the bottom side, bare laminate."
- Check in their Gerber preview that the back shows no mask, copper or silkscreen.

### JLCPCB serial number
The solid 2 x 10 mm silkscreen block on the front marks where JLCPCB prints the serial number.
On the order page, choose 2D Barcode (Serial Number), **Number only**, **Specify Position**.
Keep the number short: it is one row, and more characters means smaller text.

- If you order without a serial number, delete the block first, or it may be printed as a white bar.
- Don't use the old `JLCJLCJLCJLC` text. JLCPCB ended order numbers in May 2026 and asks for it
  not to be added. No mark is added by default.

Source: https://jlcpcb.com/help/article/how-to-mark-on-pcb (updated 2026-05-22, read 2027-01-02).

## Why bare FR4
Epoxy bonds well to the board's own glass-epoxy laminate, with no coating in between to peel off.

| Surface | For gluing |
|---|---|
| Bare FR4, sanded | Best |
| Matte solder mask, scuffed | Good, probably enough for a lightly loaded flap |
| Glossy solder mask | Fair: smooth, and only as strong as the mask's grip on the board |
| Silkscreen | Poor: an extra ink layer that can lift |
| Bare copper, HASL or ENIG | Poor: smooth metal, and copper oxidises |

## Gluing the legs
Use a toughened two-part epoxy, such as 3M DP420 or J-B Weld. Check the datasheet's low-temperature
rating. Avoid ordinary super glue as the only bond: it is brittle and weak in peel and shock.

1. Sand both faces with 120-220 grit. Wear a mask and wet-sand the FR4; the glass dust is harmful.
2. Wipe both with isopropyl alcohol and let them dry.
3. Apply epoxy and clamp lightly, so the glue isn't all squeezed out.
4. Leave for the full cure time.

Print material: PLA, PETG, ABS and ASA all work if sanded; PETG is the fussiest. Avoid nylon,
polypropylene and TPU. A wide foot with a few shallow grooves helps more than changing glue.

## Before flight
This is general guidance and has not been tested on this part. Glue a test leg to a scrap board,
freeze it, and check the bond before relying on it.
