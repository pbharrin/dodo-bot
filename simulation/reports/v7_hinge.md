# Dodo v7 toe hinge position

Keep **60 mm** as the simulation reference. If 35° is a firm mechanical
limit, **65 mm** is the better candidate to prototype. Neither has a large
demonstrated margin. Before freezing the hardware, test a realistic stop
and check the ankle drum and hinge in CAD. No manufacturing geometry was changed.

![Paired hinge sweep](v7_hinge.png)

## Findings

The [grid](v7_hinge_grid.json) used eight 20 s forward episodes per setting,
seeds 0–7, no pushes. At a 0.30 m/s command, 30 and 35 mm had 7 and 2
falls respectively. Every position from 40 through 90 mm finished all
eight episodes. Moving the hinge forward shifted the late-stance centre of
pressure forward and increased ankle torque. The mean late fore-aft impulse
changed from propulsion to braking near 70 mm.

| Hinge mm | Speed m/s | Battery W | Wh/km | Late CoP mm | Late impulse N·s | Late ankle RMS N·m |
|---:|---:|---:|---:|---:|---:|---:|
|40|0.303|40.42|37.10|34.0|+0.438|3.17|
|45|0.296|38.84|36.39|39.9|+0.398|3.51|
|50|0.292|38.10|36.28|44.9|+0.330|3.80|
|55|0.287|37.67|36.43|49.4|+0.253|4.07|
|60|0.283|37.37|36.70|53.5|+0.173|4.34|
|65|0.279|37.21|37.11|57.3|+0.090|4.58|
|70|0.274|37.16|37.62|60.8|+0.001|4.80|
|90|0.260|37.28|39.87|71.7|−0.342|5.42|

The [matched-speed check](v7_hinge_matched.json) adjusted commands to
0.282–0.300 m/s for 45–65 mm. Mean speeds were 0.2786–0.2795 m/s.
Wh/km in 5 mm increments: 37.75, 37.40, 37.21, 37.12, 37.11.
The 50 mm advantage at equal command came from speed; at equal speed
60 and 65 mm are effectively tied. This comparison reuses the grid seeds.

## Disturbance tests

[Validation](v7_hinge_validation.json) used eight pushed 20 s forward trials
(20–27) plus four pushed 15 s trials each of slow forward, reverse, side,
turn and stand (28–31). The 45 mm setting fell once. Maximum flexion was
46.7°, 44.4°, 39.1°, 29.6° and 26.3° at 45–65 mm respectively. All
excursions past 35° occurred in pushed forward walking.

[Holdout](v7_hinge_holdout.json): 24 additional pushed forward trials per
position (40–63, 20 s). All stayed upright. Seed 61 produced the largest
flexion at all three positions: 58 mm reached 37.45°, 60 mm reached 35.57°
and 65 mm reached 33.51°. MuJoCo's soft limit permits overtravel; these are
potential stop impacts, not measured impact loads. Inter-leg proxy contacts
occurred at all three positions on seeds 49 and 59. The 65 mm result does
not guarantee clearance or reliable operation on untested terrain.

## Model and checks

Native MuJoCo, frozen `v7_warp_150m` controller, 500 Hz physics, 50 Hz
commands, nominal drive, no added latency. Same [force-plate method](v7_gait.md):
discard first 2 s for speed, energy and force metrics; late means final
quarter of loaded stance. Peaks include startup. Wh/km = mean battery W
divided by 3.6 times mean speed. No motor overspeed in 356 trials.

Both hinges move together. Contact pads span −50 to +110 mm relative to
the ankle with 6 mm relief either side of the pivot. To approximate mass
redistribution, transfer a uniform 80 × 12 mm strip at 0.50 g/mm between
foot and toe, centred 2 mm below the axis. Preserve total mass, neutral
CoM and locked-foot inertia. Across the grid the maximum absolute change
in the locked mass matrix was 1.2e−16 or less. Baseline speeds reproduced
the original gait study within 3e−9 m/s. The 0.35 N·m/rad spring and
0.025 N·m·s/rad damping stay fixed. Only physics geometry is varied;
render meshes remain nominal. Alternate pivots need actual CAD inertias,
clearance checks and controller retuning before design selection.

```sh
.venv/bin/python simulation/analysis/hinge_v7.py
.venv/bin/python simulation/analysis/hinge_v7.py --validate 45 50 55 60 65
.venv/bin/python simulation/analysis/hinge_v7.py --matched
.venv/bin/python simulation/analysis/hinge_v7.py --holdout
.venv/bin/python simulation/analysis/hinge_v7.py --plot
```
