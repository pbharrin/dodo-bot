# DB-LEG-001 B — integrated left leg

[Editable SolidCraft](../source/DB-LEG-001_B.sc) · [STEP](../assemblies/DB-LEG-001_B.step) · [Modular baseline](DB-LEG-001_A.md)

![Left leg with integrated drum carriers](DB-LEG-001_B.png)

## Architecture

The native timeline starts from [Rev F](DB-KNE-001_F.md). Its fork,
tabs and mounting hardware are suppressed. Four copies and a final move
place the five drives. Changes to the common core precede the `orient
drive` features. The five structural parts are named for the upstream
output that carries them:

| SolidCraft body | Integrated parts |
|---|---|
| Output | Yaw drum, upright and roll motor plate |
| Roll Output | Roll drum, cheek and pitch motor plate |
| Pitch Output | Pitch drum, thigh and knee motor plate |
| Knee Output | Knee drum, shank and ankle motor plate |
| Ankle Output | Ankle drum, hock, foot and outer hinge knuckles |

This is a packaging model in the v6 rest angles (+25°, −40°, +15°).
The pitch origin is (0,0,0), X forward, Y left, Z up. All dimensions
below are mm. The 2 mm cord design is retained; the drum envelopes
still omit detailed grooves and winding. No simulation changes.

| Dimension | A | B |
|---|---:|---:|
| Hip pitch to knee (`UpperSpan`) | 130 | 165 |
| Knee to ankle (`LowerSpan`) | 147 | 165 |
| Roll axis above pitch (`RollLift`) | 40 | 40 |
| Yaw motor mounting plane above roll (`YawLift`) | 95 | 40 |
| Roll axis lateral offset from yaw | 121 | 0 |
| Hip pitch height over sole | 329.81 | 378.92 |
| Overall Y span | 272.73 | 208.49 |
| Bodies | 243 | 208 |

Yaw is a vertical line through X=Y=0, intersecting the roll axis.
`YawLift` measures to the mounting plane, not the center of the drum.
The yaw motor sits 35° outboard of rearward; the knee motor sits
48° forward of vertical from its pivot, 23° off the thigh line. The
pitch, knee and ankle motor mounting planes coincide at Y=−43.
The fore/aft envelope is −123.39 to +132.70 and Z is −378.92 to
+165.70. At 200 hip spacing the mirror plane is Y=−100; minimum Y
of −85.10 leaves at least 29.8 between reflected legs at rest.

## Checks and limits

- A first geometric estimate for stacking is 77.125 + 46.265 + 33 =
  156.39, before the structural webs and motor clearance. At 160/160
  the shank web intersected the ankle motor by about 569 mm³.
  165/165 cleared. These trials do not establish a minimum.
- SolidCraft measured 77.125 on all five drives and both spans at 165.
  A 167/167 rebuild and return to 165/165 tracked the bearing axes
  with no feature errors. Both toe pin radial gaps measured 0.20.
- Saved assembly: 208 solids, zero overlaps, no skipped or unchecked
  pairs. STEP reimport: 208 valid solids, one shell each. The pitch and
  roll output bodies approach to 1.0 mm at rest. Check the moving
  assembly before deciding on structural cutouts.
- Joint-specific sectors, hard stops, moving clearance, cord paths,
  assembly access and print splits still need review. The integrated
  solids represent load paths, not a qualified one-piece print design.
