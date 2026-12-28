# Dodo v7 — mechanical model

![MuJoCo home pose, front quarter and side](dodo_v7.png)

[Model](../models/dodo_v7.xml) · [Mass and inertia manifest](../models/dodo_v7_manifest.json) · [Generator](../models/build_model_v7.py) · [CAD assembly](../../cad/reports/DB-BOT-001_A.md)

Run `uv run simulation/models/build_model_v7.py` from the repository root
with `solidcraft-cli` installed. Keep `meshes/v7` next to the XML. Use
`--profile heavy --battery-g 900 --out simulation/results/local/heavy`
to generate a separate build. MuJoCo 3.17.0, SI units, +X forward, +Y left.

## Phase 1 results

All three builds compiled and passed the generator's checks. The home
pose is imposed; these are not balance or gait tests.

| Profile | Printed parts | Pack | Total | Home CoM X / Z, mm |
|---|---:|---:|---:|---:|
| light: 2 walls, 15% | 1,912 g | 750 g | 8.704 kg | −17.9 / 367.3 |
| target: default | 2,000 g | 825 g | 8.867 kg | −17.7 / 368.9 |
| heavy: 4 walls, 30% | 2,843.6 g | 900 g | 9.785 kg | −16.5 / 367.7 |

The default scales the light slice distribution to the print target. It is
not a qualified print recipe. Totals agree with the [mass budget](../../cad/reports/robot_mass.md)
within 0.1 g before rounding. Update the cached family weights from
`uv run cad/source/robot_mass.py` if the design or slice settings change.

- 429 closed tessellated bodies from DB-BOT-001 A, excluding two keepouts
  from mass and rendering. Thirteen rigid links including the floating torso.
  Default torso 2.843 kg, each moving leg 3.012 kg. CoM Y within 0.001 mm
  of center. Home hip pitch height 378.92 mm; floating origin at yaw height
  458.92 mm. Hip spacing 200 mm; roll 40 mm above pitch; both links 165 mm.
  The 46 mm mounting-plane offset is not the yaw joint offset.
- All 12 joint origins checked at home; positions and orientations matched
  the CAD sweep transforms at two asymmetric poses. Ten control channels,
  19 position coordinates and 18 velocities. Toe hinges are unactuated.
  The two toe coordinates interrupt the v6 actuator order: map by joint ID
  before policy replay. Include both toe and heel contact sensors.
- Four contacts on each heel and toe at home, zero proxy self-contacts.
  A 0.1 µm contact margin avoids rounding artifacts at zero height.
  Each foot spans X −77 to +83 mm with a 12 mm break at the toe hinge.
  Hip pitch limited to −50°/+35° because the [isolated CAD sweep](../../cad/reports/DB-LEG-001_D.md)
  found contact at −55°/+38°. Other limits follow CAD. Combined clearance
  is not guaranteed.

## Approximations

Each component has uniform effective density over its full CAD mesh
(0.15 mm tessellation tolerance). Sum centered tensors using parallel-axis
shifts before simplifying visuals. The manifest uses local centers and
inertias about those centers in rest-aligned link axes. Motor housings
represent complete motors; only relative rotor spin is reflected through
the rigid ratio as armature in Phase 1. [Phase 2](v7_drive.md) adds input
drum and screw spin and updates the integration settings.

Driver mass is volume-weighted over board, sink, chip and terminals.
Split brace hardware 84/16 between bolt and nut, motor hardware 86/14
between screw and washer. Slider bearings ride with sliders; main bearings
stay on the parent. Lump 6 g per drive at the magnet, 250 g harness at
the pack bands, 90 g per electronics board, and 35/15 g at each sole/toe.
The centered battery envelope is provisional.

Contact proxies cover sole boxes, motor and drum cylinders, terminals,
deck and cowl. Legs collide with each other and the floor; torso proxies
contact the floor only. Check adjacent parts, wiring, torso-to-leg and
within-leg clearance separately in CAD. The inherited position gains and
10 N·m limits are placeholders, as are toe stiffness 0.35 N·m/rad and
damping 0.025 N·m·s/rad. No dynamic performance or runtime claim.
