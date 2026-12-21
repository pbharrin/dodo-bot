# DB-KNE-001 D — knee cartridge to DB-THI-001 A thigh fork

[Editable assembly](../source/DB-KNE-001_D.sc) · [Assembly STEP](../assemblies/DB-KNE-001_D.step) · [Chassis STEP](../step/DB-KNE-001_D_chassis_prototype.step) · [Fork STEP](../step/DB-THI-001_A_fork_prototype.step)

Prototype interface, dimensions in mm. The gold fork clamps to four raised
lands on the driver side. Both rails carry load to the hip-end bridge.
The bridge is a blank for the future hip pitch output, not a bearing seat.

![Driver side of the cartridge with the gold thigh fork](DB-KNE-001_D_mount.png)

## Datums and fit

Use the [cartridge frame](DB-KNE-001_A.md): motor mounting face at Z=0,
driver at negative Z, +X toward the knee. The parallel knee and hip pitch
axes are at (77.125, 0) and (−52.875, 0), respectively, from the v6
130 mm thigh. `hipX = pitchAxis - thighLength` locates the midpoint of the
18 mm bridge. This defines the pitch-axis line, not its lateral stack.

| Interface | Nominal geometry |
|---|---|
| Mount centers | All four (±31, ±44); `mountX`, `mountY` are half-spacings |
| Chassis | 8 thick + 2 raised pad; Ø14 land, Ø4.5 through |
| Fork | Z = −18 to −10; 16 wide rails, 72 clear between them, 104 overall; Ø4.5 through |
| Fasteners | 4 × M4×25 socket head, 8 × Ø9 × 0.8 washers, 4 × M4 nuts (3.2 high) |
| Grip | 18 plastic + 1.6 washers + 3.2 nut = 22.8; 2.2 thread projection |

The four `M4 stack` bodies represent clearance envelopes including circumscribed
nut cylinders. The screws enter from the motor face. Fit them before the
drum, add the fork over the protruding screws, then washers and nuts.
Clamp friction carries shear until slip; the clearance holes are not precision
locators. Center the fork in a fixture before tightening. Check preload
retention in warm PETG and decide on positive location or sleeves after
testing. Recheck projection if substituting locknuts.

## Verification

- SolidCraft: all 23 bodies checked, zero interferences. Changing `mountY`
  from 44 to 45 and back moved the tabs, holes, rails and fasteners together.
  No rebuild errors or collisions at either setting.
- CadQuery STEP reimport: 23 valid solids; both part exports individually
  valid. Four coplanar 138.03 mm² annuli at Z=−10 touch the fork. Minimum
  hole-edge to fork-edge material is 5.75. Nearest driver stack gap is 6.9.
  The wire notch opens into a 6 mm gap from Y=30 to the rail at Y=36.
  Verify actual cable diameter, bend radius and exit direction on the bench.
- Rotating the modeled output, sliders and screws about knee +Z at 5°
  intervals from −60° to +60° gave ≥30.2 clearance to the fork and mounting
  hardware. Recheck after correcting the preliminary drum and adding rope.
- Ø12 straight tool envelope clears all four nuts and passes the motor
  by 1.56. At neutral the drum obstructs the two +X heads. For service,
  rotate to +40° for (31, 44) and −40° for (31, −44); each has 14.38
  clearance to the modeled rotating parts in its service position.

## Stiffness study

For a first rigid-fixture comparison, isolate `Chassis` in TopOpt. Pick
the four annular faces on Z=−10 as separate supports, holding X/Y/Z.
Sample points on them: (−26, ±44, −10) and (36, ±44, −10). Preserve
the Ø4.5 bore walls, washer seats, pad faces and load-bearing material
under them. Preserve motor, encoder, driver, spindle, brace and stop fits.
Check the preserved geometry after optimization. For a full-material
comparison suppress the six pocket cut in a copy of D; earlier chassis
revisions lack these supports. Use identical supports and loads for both.

This fixture assumes no slip and a rigid fork. It will underpredict compliance
at the hip. Confirm assembled stiffness with the actual hip restraint, bolt
preload and rope pretension. No structural load rating has been established.

At 1.27 g/cm³ solid PETG the chassis is 178.86 g (+8.66 vs C) and the fork
45.26 g before hardware. Account for the fork in the thigh link, not twice
in the actuator. Print candidates: fork flat on its outer face, chassis
spindle up with support under the pockets and lands. Validate pad coplanarity,
washer seating and hole clearance before load testing.
