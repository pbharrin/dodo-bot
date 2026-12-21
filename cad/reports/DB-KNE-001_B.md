# DB-KNE-001 B — tapered chassis

[SolidCraft](../source/DB-KNE-001_B.sc) · [Assembly STEP](../assemblies/DB-KNE-001_B.step) · [Rev A baseline and outstanding fits](DB-KNE-001_A.md)

Both corners at the output end of the 8 mm PETG chassis taper toward
the spindle with R10 transitions. The +Y side keeps a wider landing for
the homing post. The flange and rope path are still Rev A placeholders:
the reference R62 is an inner wall, not the rope surface. Do not use
the placeholder for rope tracking or transmission ratio calculations.

| Chassis | A | B |
|---|---:|---:|
| Solid volume (cm³) | 152.76 | 143.68 |
| Solid PETG at 1.27 g/cm³ (g) | 194.01 | 182.48 |

The reduction is 11.53 g (5.94%) at full density. The printed-parts
estimate becomes 362.9 g before slicing. Use Rev A's print orientation
and compare slicer results at the same perimeter and infill settings.

STEP reimport: 18 valid solids. Minimum plan-view margins to the
outer plate edge are 2.29 mm from the Ø43 shoulder, 4.70 mm from
the Ø7 stop post and 8.20 mm from the Ø9 driver bosses. These measure
material around the footprints, not strength under homing loads.
Both new sketches solve at zero DOF. SolidCraft rebuilt at 79.125 mm
axis spacing and returned to 77.125 mm with no feature errors or
interferences in either neutral assembly.
