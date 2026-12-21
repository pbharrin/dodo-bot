# DB-KNE-001 A — knee cartridge packaging study

[SolidCraft source](../source/DB-KNE-001_A.sc) · [Assembly STEP](../assemblies/DB-KNE-001_A.step) · [Inputs and provenance](../actuator_assumptions.md)

2026-12-16. Static multibody study, not a print release. Dimensions in mm.
The motor mounting face is at the origin. The knee axis passes through
(77.125, 0, 0). To place on the thigh, map cartridge (+X, +Y, +Z) to
thigh (−Z, −X, +Y) and translate the knee axis to the knee pivot.
The drawn position is q = 0, i.e. the v6 shank's −40° rest orientation.
The assembly does not contain a motion joint. The simulation is unchanged.

## Geometry checked

- SolidCraft: 18 closed bodies, zero neutral interferences, no skipped pairs.
  All four section sketches solved at zero DOF. Changing `pitchAxis` from
  77.125 to 79.125 moved the output, bearing and brace end by 2; restoring
  it returned all three without feature errors. STEP reimport: 18 valid solids.
- Chassis: 8 thick, Ø27 window, four Ø4.5 through on Ø40 at 45° with
  driver-side Ø8 × 4.4 recesses (3.6 floor). Four Ø9 × 6 pedestals at
  (±28.3, ±25.9) with Ø4 × 6.7 pilots; 2.2 radial wall around Ø4.6 inserts.
  The 26-wide notch reserves a wire exit. Check the loop and connector access.
- STEP face separation: 1.5 between magnet and chip. The holder starts 1
  below the motor face to reproduce the measured 15.5 projection. The rotor
  pilot and `chipSetback` of 3 from the sink's near face are assumptions.
  Verify on hardware; adjust `tower` after measuring. The terminal block is
  a keep-out. The modeled stack uses 6 + 22.1 = 28.1 rather than the quoted
  26.6 overall pending confirmation of the height datum.
- Ø40 spindle; two 40 × 50 × 6 bearings seated 6 into opposite faces of
  the 32.2 drum. Ø28 × 7 seat in the brace with Ø24 access. Fits are nominal.
  The reference Ø15.15 journal would interfere by 0.15 diametrically with
  the Ø15 bore. This study uses Ø15; print a fit coupon before selecting offsets.
- CadQuery STEP sweep: rotated Output, sliders and screws together about
  local +Z every 5° from −60° to +60°. Minimum separation to input, brace
  and motor respectively: 0.625, 1.5 and 1.5. The two Ø7 dogs on R29
  touch the fixed Ø7 post at the limits (zero intersection volume); at
  ±61° each overtravel test intersected the chassis by 3.52 mm³. These
  are geometric stops only. Check post stiffness and repeated homing loads.

## Before printing

The pinned upstream drum hashes matched. Imported reference parts stayed
outside the repo. This is independently drawn interface geometry: a 130°
sector with R62 track and R68 lips, smooth R8.5 input envelope, and two
provisional slider blocks with straight adjusters. Resolve the 3.5-pitch
helix, rope anchoring, slider bearings, screw capture, output attachment,
brace retention, and loaded rope path before manufacturing. The R7 groove
root would leave only 0.5 to the Ø3 ties on R5; the envelope overstates
that wall. Check tolerance and runout against the 0.625 lip clearance.

PETG at 1.27 g/cm³, **solid-volume estimates**, excluding purchased parts:
chassis 194.0 g, brace 36.6 g, output 113.6 g, input 17.8 g, slider pair
8.0 g, holder 4.4 g. Total 374.4 g versus the 230 g printed-parts estimate.
Slice before revising the mass model. Candidate orientations: chassis
spindle up (support under the plate around the pedestals), brace bearing
pocket up, drums axis vertical, holder tower up, sliders cord ports vertical.
Check overhangs, bearing shoulders and stop strength before choosing splits
and print settings. No individual part exports are released.
