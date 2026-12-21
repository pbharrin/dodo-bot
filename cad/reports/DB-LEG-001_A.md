# DB-LEG-001 A — left leg layout

[SolidCraft](../source/DB-LEG-001_A.sc) · [STEP](../assemblies/DB-LEG-001_A.step) · [Batch generator](../source/leg_layout.py)

![Left leg, gold structural parts and orange output drums](DB-LEG-001_A.png)

Open the assembly with [Rev F](../source/DB-KNE-001_F.sc) alongside it.
Five linked copies share that source. Each includes the fork, four M4×25
mounting stacks and the original knee sector. Gold adapter blanks seat on
the R33 backs of the drums and meet the next fork or the foot. Their
retention hardware, joint-specific sectors, rope paths and motion joints
are still open. This is a static layout for reviewing the structure.

Coordinates in mm: +X forward, +Y left, +Z up. Hip pitch is the origin.
The v6 pitch angles are +25°, −40°, +15°. `Thigh` and `Shank` are axis
distances, 130 and 147. Roll is 40 above pitch. `HipRise` is yaw above
roll: the first layout at 40 hit the knee fork. Centering yaw over the
foot at Y = −56 caused yaw/pitch clashes at 55; 95 clears at rest.
Roll is at Y = 65, **121 mm outboard of yaw**. This is a substantial
departure from the simulation and a priority for the next layout.
At 200 mm yaw spacing the mirror plane is Y = −156. All bodies
lie between Y = −146.1 and 126.63, leaving at least 19.8 mm between
mirrored legs at rest. The toe pivot is 60 forward of the ankle and 6
above the sole to accommodate the pin, unlike the simulation's floor pivot.

SolidCraft checks: 243 closed bodies, 20 mount stacks, zero overlaps
and no unchecked pairs. All ten adapter interfaces measure zero gap.
Ø4 pin in Ø4.4 bores gives 0.2 radial clearance. Plate and toe occupy
160 × 80 × 12 together. Changing lengths to 132/149 and restoring
130/147 gave those distances between bearing axes without feature errors.
Clearance through joint travel and structural performance are untested.
