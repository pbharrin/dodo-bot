# Rev D and Rev F — static chassis stiffness baselines

This is a **chassis-only** comparison for the [radial load screen](knee_radial_screen.md).
No topology optimization runs here. The original [Rev D STEP](../step/DB-KNE-001_D_chassis_prototype.step)
includes the six pockets, all four thigh tabs and the spindle. The optional
blank is the same native design with only the six-pocket cut suppressed.

## Results at 100 N

| Chassis | Max mesh size (mm) | Tetrahedra | Closure (mm) | Stiffness (N/mm) | Relative pitch (°) | Peak vertex motion (mm) |
|---|---:|---:|---:|---:|---:|---:|
| Rev F, 168.68 g | 3.0 | 35,722 | 3.198 | 31.27 | 3.34 | 4.297 |
| Rev F, 168.68 g | 2.5 | 44,375 | 3.204 | 31.21 | 3.35 | 4.300 |
| Rev D, 178.86 g | 2.5 | 42,707 | 3.095 | 32.31 | 3.23 | 4.188 |
| Rev D, 178.86 g | 2.0 | 75,393 | 3.106 | 32.20 | 3.24 | 4.205 |
| Blank, 191.13 g | 2.5 | 45,850 | 2.348 | 42.59 | 2.43 | 3.179 |
| Blank, 191.13 g | 2.0 | 83,876 | 2.357 | 42.43 | 2.44 | 3.191 |

The [Rev F chassis](DB-KNE-001_F.md) includes the long spindle bores and
wider motor recesses, **without hardware in them**. At the same 2.5 mm
mesh setting it is 3.4% less stiff than Rev D. Refining Rev F from 3 to
2.5 mm changed closure by 0.18%. At 100 N, the spindle moves −2.696 mm
and the projected motor axis +0.508 mm. Use this as the unbraced control
for the assembly study, not as a prediction for the complete cartridge.

On Rev D the six pockets save 12.27 g (6.4% at solid density) and reduce predicted
closing stiffness by 24.1% relative to the blank. On the finer Rev D mesh,
the spindle moves −2.630 mm and the projected motor axis +0.476 mm.
Refinement changed closure by less than 0.4% for both designs. Relative
free-DOF residuals were below 1.2 × 10⁻¹⁰. This checks numerical consistency,
not the fixture or printed material assumptions. For the low-load bench
test, Rev D's predicted closures at 5, 10 and 15 N are 0.155, 0.311 and
0.466 mm respectively. These are linear scalings of the same solve.

## What the number means

Stiffness is closing force divided by the reduction in axis spacing at
the load plane. Use N/mm; higher is stiffer. Positive X runs from motor
to spindle. Average the X displacement over the Ø40 bearing support.
For the motor, average the X displacement of the bolt bores and project
their rotation to Z = 51.85 mm. The rotation is the difference in mean
Z motion between the two bolt rows divided by their X separation. This
assumes a rigid motor following the bore motions, without modeling the
stiffening effect of its mounting flange. The spindle pitch estimate fits
a straight line to X motion versus Z along the bearing support.

Use T01's four fully fixed pad faces, balanced motor and spindle tractions,
100 N closing load and isotropic PETG (E = 2100 MPa, ν = 0.38). Forces
are normalized by the meshed face areas. The motor couple uses the
meshed lever arm. This is a linear elastic estimate; it excludes the
brace, contact, slip, printing anisotropy, heat and creep. It does not
predict a collision load, rope pretension, or assembled knee stiffness.

## Reproduce

```sh
uv run cad/source/knee_baseline.py
uv run cad/source/knee_baseline.py --revision F
uv run cad/source/knee_baseline.py --compare-blank --sizes 2.5 2
```

The first two commands need only the respective STEP and `uv`. The last also uses
SolidCraft CLI (`--cli` overrides the Mac path) to export the blank into
a temporary directory. Netgen generates curved tetrahedra. NGSolve uses
quadratic displacements, small strain and a sparse direct solver. The
script checks CAD volume, support and load surface selection, theoretical
versus meshed areas, free-DOF equilibrium and the identity
`Fᵀu = closing force × closure`. Peak sampled vertex motion is a separate
diagnostic; it is not the spacing change.

## Bench correlation

1. Reproduce the four-pad fixture and record print settings, temperature,
   clamp hardware and tightening. If the existing bench clamps elsewhere,
   model those restraints before comparing results.
2. For a chassis-only check, remove the rope and brace. Use a stiff dummy
   motor arbor on the motor bolt pattern and a load collar on the spindle.
   Apply equal, opposite forces along the center line at Z = 51.85 mm,
   using an inline force gauge. Measure arbor and spindle motion at the
   same height relative to a common reference with 0.01 mm indicators.
3. Zero after seating the fixture, then start at 5 N and step to 10 and
   15 N if the response is reversible. Measure the difference between the
   two indicators. Unload between cycles, repeat three times, and record
   any residual offset. Fit the slope of force versus closure over the
   reversible range. Check arbor compliance separately.
4. Repeat with the brace installed to quantify its contribution. Use this
   second value for the assembled load path. Unknown rope tension is not
   needed for either test.
