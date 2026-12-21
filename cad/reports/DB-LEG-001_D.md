# DB-LEG-001 D — mechanical refinement

[SolidCraft mechanism](../source/DB-LEG-001_D.sc) · [STEP at rest](../assemblies/DB-LEG-001_D.step) · [Rev C methods](DB-LEG-001_C.md)

![Revised motor positions and carrier geometry](DB-LEG-001_D.png)

## Changes from C

The yaw motor sits 43° outboard of rearward, the roll motor 7° above
horizontal and the hip pitch motor 10° above rearward. The ankle motor
is 36° behind vertical about the ankle. The yaw mounting plane is 46 mm
above roll, up 6 mm. Roll remains 40 mm above pitch. The yaw axis is
unchanged: moving the reference point along Z does not change its line.
The upright has R3 shoulders. The pitch plate spine now spans Z = −4
to +8 instead of −10 to +8. Its strength needs checking under load.

Both links remain 165 mm; the 2 mm cord envelopes are retained. All
five motor offsets measured 77.125 mm. Moving `YawLift` from 46 to 47
and back moved the lower yaw bearing center from Z = 124 to 125 and
back without errors. Rest: 208 bodies, no interference or skipped pairs.
STEP reimport: 208 valid solids, one shell each.

## Motion

The [Rev C procedure](DB-LEG-001_C.md) with the D files screened the
same 404 synchronized samples with zero detected overlaps. Exact checks
at Forward 9 and Reverse, Sidestep and Turn 65 also cleared. The closest
non-toe moving mesh gap in each clip was about 0.625 mm at the drum lip.

| Joint | First interference in C | D isolated sweep |
|---|---|---|
| Yaw | −27° | Clear −30° to +30° |
| Roll | +19° | Clear −25° to +25° |
| Hip pitch | −47°, +29° | Contacts at −55°, +38° |
| Knee | −34° | Clear −60° to +60° |
| Ankle | None | Clear −60° to +60° |
| Toe | None | Clear −35° to 0° |

These are 1° samples relative to rest, **not hardware limits**. At
−54° the pitch plate and thigh have just 0.095 mm clearance. At −55°
they overlap by 1.28 mm³. At +35° the hip and knee motors have 3.90 mm
clearance; at +37° they have 1.30 mm. At +38° the mesh showed a 0.0045 mm
gap but exact intersection measured 0.0040 mm³ of overlap. The screening
script now flags positive gaps up to twice the mesh chord tolerance.
Exact checks at both knee and ankle endpoints found no overlaps.
The original sweep studies remain available to reproduce collisions;
do not home against a carrier or motor. Combined extrema, a second leg,
torso, wiring, rope paths, deflection and dynamic balance remain untested.

## Installation order and service pose

1. Install the motor screws **before** the heat sinks, drivers and
   terminal blocks. At rest, 20 straight Ø7.5 × 35 mm probes starting
   0.02 mm outside the M4 heads hit only those electronics.
2. With electronics fitted, Ø10.5 × 35 mm socket envelopes starting
   0.02 mm above the brace face cleared 19 of 20 nut positions, excluding
   each bolt and nut itself. The roll terminal blocked pitch nut 4.
3. In SolidCraft, go to **Pitch nut access**, step **15** (−15° roll).
   All four pitch sockets clear there, with zero assembly interference.
   Use **Rest** to return to neutral. Check real tool barrel and handle
   dimensions separately; the probes test straight approach only.
