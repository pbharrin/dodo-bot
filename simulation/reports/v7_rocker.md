# Dodo v7 sole curvature study

**Keep the flat articulated sole as the reference.** The flat foot already
rolls effectively with this policy. Rounding the heel increased peak force;
rounding the hinged toe achieved little. A flat heel and a **rigid** curved
toe is a promising simpler alternative if hardware complexity matters.
No change to the physical foot or trained policy is implied.

![Effective roll-over paths, heel and toe forces, matched-speed results](v7_rocker.png)

## 1. Effective roll-over shape

For each foot, project the vertical-force-weighted mean of world contact
positions into a moving shank frame centred at the ankle. Up runs from
ankle to knee; forward is perpendicular to it and to the joint axis.
Sample 101 equally spaced points per stance, interpolate through brief
dropouts, average strides within seed and then average the eight seeds.
Fit a circle by minimizing squared radial residuals, with the centre above
the ankle. This includes double support. A fitted radius describes a gait,
not a dimension to copy onto the shoe.

| Flat foot | Actual speed | Radius | RMS radial error |
|---|---:|---:|---:|
| Hinged | 0.283 m/s | 159.5 mm | 1.42 mm |
| Locked | 0.247 m/s | 230.5 mm | 2.37 mm |
| Hinged, matched trials | 0.248 m/s | 169.4 mm | 1.33 mm |
| Locked, matched trials | 0.248 m/s | 231.0 mm | 2.41 mm |

The [baseline traces](v7_rocker_base.json) include both MuJoCo boxes and
flat convex hulls. Their mean speed, energy and peak forces match to four
decimal places. The dashed arcs approximate, but do not fully capture,
the late-stance changes of direction.

## 2–4. Independent curves, combinations and full rockers

Fixed 160 × 80 mm envelope, 12 mm pad section, 60 mm hinge, 12 mm hinge
gap, 0.35 N·m/rad spring and 0.025 N·m·s/rad damping. A circular end
rises by `R − sqrt(R² − u²)` from a horizontal tangent. Remove material
from the contact surface only; hold body inertias fixed. The visual meshes
are nominal. Rigid tests weld the toe at neutral, retaining the gap.

Eight paired 20 s trials per point, seeds 0–7, 0.30 m/s command, no pushes.
The [screen](v7_rocker_screen.json) varied heel, toe and both ends with
30 mm runs at radii 75, 100, 125, 150, 200, 300 and 500 mm.

| Hinged sole | Finished | Mean peak vertical N | First 20 ms N·s | First 50 ms N·s | Wh/km |
|---|---:|---:|---:|---:|---:|
| Flat | 8/8 | 259.6 | 4.080 | 6.663 | 36.70 |
| Heel R125 × 30 | 8/8 | 308.5 | 4.323 | 6.716 | 37.57 |
| Heel R500 × 30 | 8/8 | 281.4 | 4.168 | 6.676 | 37.06 |
| Toe R125 × 30 | 8/8 | 258.6 | 4.069 | 6.651 | 36.72 |
| Both R125 × 30 | 8/8 | 308.6 | 4.319 | 6.708 | 37.61 |
| Heel R200 × 15 + toe R100 × 40, 16 facets | 8/8 | 276.7 | 4.117 | 6.679 | 36.63 |

R125 × 30 heel increased peak initial loading rate from 126 to 153 kN/s.
Its filtered pressure path travelled less (168 vs 238 mm), but that
doesn't imply gentler touchdown. The force spike changed more than the
50 ms impulse. Shorter heel runs helped, but the small energy differences
do not justify the impact penalty.

Full circular profiles shared a tangent 30 mm ahead of the ankle, spanning
both pads at neutral. R350 was the tightest tested that leaves ≥2 mm at
the ends. Both locked and hinged feet fell in every R350 and R400 trial.
Each finished 7/8 at R500 and 8/8 at R750 and R1000. Even the best of
these complete hinged sets used 39.35 Wh/km vs 36.70 flat.

[Refinement](v7_rocker_refine.json) tested 15 and 40 mm runs and mixed
radii; [rigid isolation](v7_rocker_isolate.json) separated heel from toe.
The best screened dual curve by energy (R200 × 15 heel, R100 × 40 toe)
raises the ends by 0.56 and 8.35 mm. Its [resolution check](v7_rocker_dual.json)
gave 36.74, 36.64, 36.63, 36.64 Wh/km at 4, 8, 16, 32 facets per arc.
The apparent advantage over flat changes sign at coarse resolution. Peak
forces were 273.5–276.7 N throughout. [Other resolution checks](v7_rocker_resolution.json).

## 5. Equal-speed and disturbance checks

Eight fresh seeds 10–17 per profile. Adjusted commands: 0.262 m/s hinged,
0.300 rigid flat, 0.275 rigid curved. Toe-only below is R100 × 40; dual
adds R200 × 15 at the heel. Measurements at 16 facets.

| Foot | Actual m/s | Wh/km | Mean peak N | Late ankle RMS N·m | Late impulse N·s | Slip W |
|---|---:|---:|---:|---:|---:|---:|
| Hinged flat | .2480 | 40.89 | 260.3 | 4.23 | +.131 | .280 |
| Hinged toe curve | .2474 | 40.93 | 259.6 | 4.25 | +.118 | .272 |
| Hinged dual | .2474 | 40.92 | 277.7 | 4.22 | +.141 | .253 |
| Rigid flat | .2480 | 42.26 | 251.9 | 5.68 | −.569 | .354 |
| Rigid toe curve | .2473 | 40.97 | 255.4 | 4.83 | −.100 | .257 |
| Rigid dual | .2477 | 40.75 | 274.3 | 4.78 | −.091 | .250 |

Curvature recovered most of the rigid foot's late braking loss, but the
force still integrated to a braking impulse. At the same 0.30 m/s command
under pushes the rigid toe curve achieved 0.270 m/s vs 0.285 for hinged
flat. Near-equal energy at one speed does not demonstrate equivalent gaits.

Seven finalists (including hinged R125 × 30 toe) each completed 12 pushed
forward trials (20 s, seeds 20–27 and 60–63) and four each standing,
turning, reversing and sidestepping (15 s, seeds 28–31). All **196/196**
finished. The four hinged cases passed 35° on forward seed 61: flat 35.57°,
toe R125 37.99°, toe R100 38.06°, dual 35.53°. Inter-leg proxies contacted
in 20 episodes. The ankle drum collision cylinder penetrated the compliant
floor in every matched group (worst minima −4.3 to −4.8 mm). Its share
of vertical impulse rose from 0.21% on hinged flat to 1.27% on hinged dual.
Verify real ground clearance, stop travel and sole thickness before fabrication.

## Scope and reproduction

900 runs including repeats at different resolutions, 855 complete, no
overspeed. Statistics except survival, toe limits and proxy contacts use
successful trials after 2 s settling. For completed episodes mean vertical
force was within 0.5% of body weight. Fixed `v7_warp_150m`, 500 Hz native
MuJoCo, nominal mass, friction and 10 N·m drive, no added latency. Same
[stance detection](v7_gait.md) and battery model throughout. Peak is the
mean of stride maxima. Loading rate is the largest 2 ms rise in the first
50 ms from zero at onset. CoP travel sums absolute fore-aft motion after a
20 ms moving average. Slip estimates positive tangential dissipation at
floor contacts, not pad hysteresis. Clearance uses transformed profile
vertices, not mesh bounding boxes. No retraining or material deformation.

[Summary of every group](v7_rocker_summary.json) · [Analysis code](../analysis/rocker_v7.py).
Raw `v7_rocker_<stage>.json` files include the seed and command. Shape
is `[heel radius, heel run, toe radius, toe run]` in mm; −1 means full arc.

```sh
.venv/bin/python simulation/analysis/rocker_v7.py base screen refine resolution dual isolate
.venv/bin/python simulation/analysis/rocker_v7.py matched validation tip_matched tip_validation long_matched long_validation plot
```
