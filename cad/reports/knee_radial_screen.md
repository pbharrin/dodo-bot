# T01 — knee chassis radial stiffness screen

The bench ropes were adjusted until slack disappeared. **Pretension is unknown.**
This screen applies a hypothetical closing force between the axes. It is
not a conversion from joint torque or the tension of either rope. At the
drum each free span contributes its tension projected onto the line of
centers. For two symmetric spans at angle α to that line, the closing
component is `2 T cos(α)`. The actual wrap, span directions and tension
under load need to be measured.

## Setup

- [Rev D](DB-KNE-001_D.md), `Chassis`, six pocket cut suppressed. Four
  Ø14 annular fork pads fixed in XYZ. The other assembly bodies do not
  participate. This represents a rigid fixture, not the flexible thigh.
- Apply −100 N along X to the Ø40 spindle surface, distributed over its
  length, centroid Z = 51.85 mm. Approximate the opposite motor load by
  +25 N along X on each of the four Ø4.5 motor bores at Z = −1.8 mm.
  Include the missing moment using axial forces of ∓94.84 N per bore at
  X = ±14.142 mm: `Fz = −25 × (51.85 + 1.8) / x`. The pair of resultants
  balances in force and moment. This is a simplified rigid motor load
  transfer, not a prediction of individual bolt loads or preload.
- PETG preset: E = 2100 MPa, ν = 0.38, density 1.27 g/cm³. Nominal
  element size 2 mm, 3 mm minimum member, 75% retained volume, 2 mm
  protection depth. The stiffening effect of the brace, printed anisotropy,
  temperature, creep, contact and slip are outside this model.
- Scale displacements and stresses on **one fixed linear model** by
  `F / 100 N`. Peak displacement is not relative axis displacement.
  Compare an actual bearing-to-motor measurement against a model with
  matching restraints before setting an allowable load.

## First run — reject as a replacement for Rev D

![T01 candidate viewed from the motor side](knee_radial_screen.png)

The native CPU solver stopped at the 480 s optimization limit after 108
iterations, before convergence. Total elapsed solver time including the
final check was 561.7 s. The candidate retained 81.96% instead of 75%:
156.65 g solid PETG versus 191.13 g for the blank and 178.86 g for Rev D.
See the [Rev D baseline](knee_baseline.md) for an independent static solve.
The solvers use different element types; compare geometries in the same
solver before attributing a stiffness change to the optimized shape.

| Closing force | Peak displacement (mm) | 99th percentile von Mises (MPa) | Peak von Mises (MPa) |
|---:|---:|---:|---:|
| 25 N (scaled) | 0.834 | 1.43 | 3.35 |
| 50 N (scaled) | 1.669 | 2.87 | 6.70 |
| 100 N (solved) | 3.338 | 5.73 | 13.39 |

TopOpt reported 35 odd ray crossings during discretization and approximated
one of 16 preserved patches. The exported mesh is watertight and connected.
All four thigh bores passed a sampled Ø4.4 axial clearance check. The
fork-side annuli each retain about 137.45 mm² at Z=−10, but **the opposite
washer seats lost material**. Sampling each seat at radii 2.3–4.5 mm in
0.1 mm steps and 1° intervals found only 72–97% of samples within 0.01 mm
of Z=0. The worst recess was 4.10 mm. These are sample counts, not area
fractions. Protect explicit Ø9 washer lands with extra edge margin before
rerunning. Check actual shaft motion and load sharing with the brace.

## Reproduce

Use the SolidCraft CLI with TopOpt 0.13.0 installed and its `results` folder
set to `cad/topopt-results`. Run `python3 cad/source/knee_topopt.py --setup-only`
to save the input model and study JSON there. For a native solver run, start
`topopt-solver watch cad/topopt-results`, run the script without flags and
then run it with `--refresh` after the solver finishes. Local outputs are
ignored by Git. Use `--cli` and `--plugin` for non-default installation paths.
