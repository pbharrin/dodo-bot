# Rev F — assembled radial stiffness, first pass

Run `uv run cad/source/knee_assembly.py` from the repository root.
The [script](../source/knee_assembly.py) uses the Rev F [assembly](../assemblies/DB-KNE-001_F.step)
and [chassis](../step/DB-KNE-001_F_chassis_prototype.step). No optimization
or external solver service is required.

## Result

At 100 N closing force the brace carries about 67–71 N through the input
bearing. The change in distance between the two **brace seats** is small
even when the drum axes move appreciably at the rope. The four braced
cases below are sensitivity studies, not measured stiffness bounds.

| Input shaft and support | Rope-plane closure (mm) | Stiffness (N/mm) | Brace seat closure (mm) |
|---|---:|---:|---:|
| Unbraced, fully coupled M3 cores | 3.1218 | 32 | — |
| Braced, fully coupled cores, ideal journal | 0.0247 | 4,045 | 0.0149 |
| Braced, fully coupled cores, 1,000 N/mm journal spring | 0.0747 | 1,338 | 0.0146 |
| Braced, fully coupled cores, 250 N/mm journal spring | 0.2156 | 464 | 0.0140 |
| Braced, no reinforcement stiffness credited, ideal journal | 0.1564 | 639 | 0.0140 |

The journal spring is an assumed extra radial compliance in series with
the input support, not a bearing specification or a model of bolt preload.
The results do not establish whether the real joint meets 0.10 mm.

## Model and checks

- Same fixed four thigh pads and solid PETG (E = 2,100 MPa, ν = 0.38)
  as the [chassis baseline](knee_baseline.md). Use actual brace and chassis
  solids, with a no-slip, no-separation interface. Match the four Ø4
  brace holes to Ø4.4 spindle bores for meshing only. The small annular
  ledges at that joint caused overlapping elements. No STEP was edited.
- Equal and opposite radial loads at Z = 51.1 mm, midway between output
  bearing centers at 38 and 64.2 mm. Distribute the spindle force in two
  smooth axial bands, matching the resultant and bending moment. T01
  instead distributed it over the full spindle at Z = 51.85. Use the new
  unbraced control for comparisons. This load is not rope pretension.
- Represent the motor and flange as a rigid lever transmitting force
  and moment to the four motor bores. Model the small drum from Z = 33.5
  to 72.2 as a Ø14 groove-root beam with four Ø3 holes on Ø10 PCD.
  Include bending and shear. Compare no steel contribution to perfect
  strain transfer from four Ø2.4 steel cores (E = 200 GPa). Both are
  idealizations of snug threads. Ignore the detailed helical grooves.
- Solve a unit force pair at the rope and a second pair at the input
  bearing. Add the beam flexibility to the resulting FE flexibility
  matrix `C`. Solve for reaction `R = F C21 / (C22 + 1/k)` with `1/k = 0`
  for ideal radial support. Rope closure is `C11 F − C12 R`. No moment
  is transmitted across the journal. Brace seat motion compares the
  Ø28 bearing seat to a 7 mm band in the output passage at the same Z.
- At 3.0 and 2.5 mm max mesh size the braced meshes had 44,076 and
  54,638 quadratic tetrahedra. Braced closure changed by <0.1% in each
  scenario; free-DOF residuals were <2×10⁻¹⁰. Volume, reciprocity,
  positive energy and journal compatibility checks passed. This verifies
  numerical consistency, not joint behavior.

## Before comparing to the bench

The PLA stand with a clamped foot and a [one-sided saddle load](DB-JIG-001_B.md)
is a separate case. The exposed targets are not the bearing seats. Match
the stand geometry, print stiffness, support, target heights and loading
before interpreting caliper readings. Measure relative motion near the
drums as well as at the brace, using a calibrated indicator or optical
method if repeatability is inadequate. Test for unloaded play and
hysteresis. Resolve motor bearing compliance, screw preload, clamp slip,
and actual drum-to-screw load transfer before claiming an operating limit.
