# Bill of materials: humanoid neck differential

Draft generated from the Fusion assembly on 2026-12-04. Items marked **CHECK** still need confirming
against the real build. The mechanism and gear train are the MSP team's design (see the README
credits).

## Files

| File | What it is |
|---|---|
| `neck-differential.step` | Full neck assembly, including the two servos for fit |
| `stl/` | 25 printed parts; sizes and volumes in `stl/parts.csv` |

Left out of `stl/` on purpose: `Gear 2` (82 loose 3 × 25 × 25 mm slivers) and
`dynamixel connecting gear 1` (5 pins of 2 × 2 × 13 mm). They look like modelling leftovers, not
parts to print, and are still inside the STEP. CHECK.

## Printed parts (main ones)

| Part | Size (mm) | Qty in model |
|---|---|---|
| Bevel gears (`Gear 3`, `Gear 3 (1)`, `Gear 3 (1) (1)`) | 80 × 80 × 22–44 | 3 |
| Side walls (`Wall 1`, `Wall 1 (1)`, `Wall 1 (2)`) | 90 × 10–50 × 140 | 5 bodies |
| Wall cap | 90 × 2 × 90 | 1 |
| Nod connector | 38 × 38 × 43 | 1 |
| Connector pole | 25 × 18 × 25 | 1 |
| Spur gears: 20, 23 (× 3 bodies), 25 (× 3 bodies), 40 teeth | 44–84 OD × 5 | see `parts.csv` |
| Dynamixel connecting gear 2 | 44 × 44 × 13 | 1 |

## Bought parts

| Part | From the model | Qty | Source |
|---|---|---|---|
| Dynamixel servo | `MX-28AT_AR` in the model (README lists Protocol 2.0, XM/XH control table) | 2 | ROBOTIS. CHECK which model was built |
| U2D2 USB interface | README | 1 | ROBOTIS |
| Servo power supply | README | 1 | CHECK |
| Fasteners | | CHECK | |
