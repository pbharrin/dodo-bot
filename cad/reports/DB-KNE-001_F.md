# DB-KNE-001 F — motor and brace fasteners

[SolidCraft](../source/DB-KNE-001_F.sc) · [Assembly STEP](../assemblies/DB-KNE-001_F.step) · [Chassis STEP](../step/DB-KNE-001_F_chassis_prototype.step)

Use four M4×12 motor screws with 1 mm washers, as on the bench jig.
The confirmed brace fastening matches [Rev E](DB-KNE-001_E.md):
four M4×70 heads recessed inside the spindle and locknuts outside the brace.

## Motor stack (mm)

The 8 mm plate has four Ø4.5 through holes with Ø9.5 × 4.4 counterbores
on the driver side. The assumed Ø9 × Ø4.3 washers have 0.25 radial clearance.
The 4 mm socket heads stand 0.6 proud of the plate. STEP reimport measured
5.4 clearance from each head to the heat sink.

`12 − 1 − (8 − 4.4) = 7.4` reach into the motor. The mounting lugs are
approximately 7 thick, so about 0.4 may project beyond them. On the tested
motor an M4×20 seated against the face cleared both windings and rotor.
The motor solid represents clearance only, not the actual internal threads.
Verify washer diameter against `statorWasherOD` before printing.

## Checks

SolidCraft: all 47 bodies closed, zero overlaps, no unchecked pairs.
Changing `statorWasherT` from 1 to 1.2 reduced screw reach to 7.2 and
returning it to 1 restored 7.4. Assembly STEP: 47 valid solids. The
separate chassis STEP is valid, 168.68 g solid PETG at 1.27 g/cm³.
Prototype orientation: spindle up with support under the driver-side
features. The earlier Rev D stiffness estimate predates the long spindle
bores and wider washer seats.
