# DB-KNE-001 E — load-bearing hardware study

Historical revision. [Rev F](DB-KNE-001_F.md) resolves the motor screw length and brace retention questions below.

[SolidCraft](../source/DB-KNE-001_E.sc) · [Assembly STEP](../assemblies/DB-KNE-001_E.step) · [Chassis STEP](../step/DB-KNE-001_E_chassis_prototype.step)

![Fasteners and bearings with surrounding components hidden](DB-KNE-001_E_detail.png)

Left: four motor screws, gold rotor screws and four long reinforcement
screws inside the input bearing. Right: four brace bolts pass inside the
two output bearings. The locknuts are shown as cylindrical envelopes.

## Bench decisions, 2026-12-17

- The four M3×45 reinforcement screws **tap directly into the printed
  small drum** with a snug fit. Their heads sit in Ø5.5 × 3 recesses on
  the rotor side. Install them before placing the flange against the rotor.
  The CAD uses nominal Ø3 shanks and bores on Ø10 PCD, not modeled threads.
  The screws extend 0.8 past the journal into the open brace access.
- Four M3×10 countersunk screws secure the flange directly to the rotor.
  Ø3.4 clearance, Ø6 × 90° seats on Ø31 PCD and 5 mm rotor engagement
  are nominal geometry. No spacer or insert at this joint.
- Four M4×70 bolts secure the brace. Rev D's short M3 insert pockets are
  superseded. The electronics mounting bosses retain their insert pilots.

## Provisional details

The pinned test stand assembly places M4 heads in deep chassis recesses
and locknuts on the brace. Confirm retention on the actual bench. Rev E
uses Ø30.2 PCD, Ø8 × 23.7 head access, Ø4.4 × 53 spindle clearance, Ø4 × 10
brace bores and 4.9 mm nut envelopes. The 63 mm grip leaves 2.1 mm past
each nut. Only 1.0 mm separates the deep head access from the Ø20.2
passage. Check print fit, wall strength and bearing pressure before use.

Stator screw length is **not confirmed**. A provisional M4×10 through the
3.6 mm seat reaches 6.4 mm into the motor. Measure usable motor depth before
selecting screws. The motor is still an envelope, not separate races, rotor
and stator. The small drum is still a crest envelope, without thread or
groove detail. Central end retention is not included.

## Checks and analysis scope

All 43 bodies were closed, with no interference or unchecked pairs. Changing
`braceGrip` from 63 to 62 and back moved the bolt seats and tips by 1 mm
without errors. STEP reimport returned 43 valid solids. The chassis alone
is 169.14 g at 1.27 g/cm³ solid PETG, spindle up for a print study. This
excludes the new steel hardware. The [Rev D baseline](knee_baseline.md)
does not apply to this drilled spindle.

For assembly FEA distinguish close thread engagement in the input drum
from clearance along a through-bolt. Do not bond M4 shanks to the spindle
wall or weld the motor and bearing races together. The fastening envelopes
are for fit; their full-diameter shanks and solid heads are not thread-root
sections or measured masses.
