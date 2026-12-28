# What changes when Dodo's toe can bend?

With the same controller, the rigid foot brakes late in stance. The pliant
foot largely avoids that braking, carries less load on the distal segment
and demands less ankle torque. The sign change in late fore-aft impulse
holds for every paired seed, including at approximately equal speed.
This is evidence for a change in rollover mechanics, not a demonstration
of BirdBot's tendon clutch or proof that an independently trained rigid
walker would behave the same way.

![Phase-normalized gait](v7_gait.png)

## What was reproduced

* [Badri-Spröwitz et al., Science Robotics 2022](https://doi.org/10.1126/scirobotics.abg4055),
  Figs. 6–7 and Eq. 6: reproduce the published net electrical cost of
  transport from rounded inputs: 16.8 W / (1.73 kg × 9.81 m/s² × 0.75 m/s)
  = **1.320**. The 16.8 W is already net of standby. The [data archive](https://doi.org/10.17617/3.ETFG41)
  blocked automated access; no raw BirdBot traces were reprocessed.
  Dodo's analogous estimate subtracts 4.42 W auxiliary and 7.5 W idle
  from simulated battery power, with no electrical recovery. BirdBot was
  guided on a treadmill. Dodo balances freely in simulation. Do not rank
  their efficiencies from these numbers.
* [Multi-segmented Adaptive Feet, ICRA 2023](https://arxiv.org/html/2209.08499v2):
  adapt vertical and horizontal force measurements and pressure-centre
  tracking to free walking. The study pushed a leg over substrates on a
  force plate. Our late forward peak is a walking load, **not** the limit
  of traction. We did not reproduce the slip, sinking or pulley tests.

## Native MuJoCo results

Eight paired 20 s episodes per column. First two columns commanded 0.30 m/s;
the third commanded 0.26 m/s to approximate rigid speed. Same frozen
`v7_warp_150m`, flat ground, no pushes or added delay, 10 N·m cap.
Late = last quarter of each foot's loaded stance. Impulse is the signed
force integral; negative means braking along the torso's heading.

| Mean | Locked | Pliant | Pliant, slower |
|---|---:|---:|---:|
| Speed (m/s) | 0.247 | 0.283 | 0.244 |
| Electrical power (W) | 37.45 | 37.37 | 36.15 |
| Gross / net estimated cost of transport | 1.74 / 1.19 | 1.52 / 1.03 | 1.70 / 1.14 |
| Loaded duty (%) | 71.2 | 69.9 | 70.3 |
| Toe share of total vertical impulse (%) | 25.9 | 5.9 | 5.4 |
| Late toe share (%) | 72.4 | 14.5 | 12.6 |
| Late centre of pressure ahead of ankle (mm) | 79.3 | 53.5 | 51.7 |
| Late fore-aft impulse (N·s) | −0.581 | +0.173 | +0.113 |
| Late peak forward force (N) | 5.34 | 7.20 | 6.28 |
| Full stance positive / braking impulse magnitudes (N·s) | 1.46 / 1.45 | 1.07 / 1.07 | 0.97 / 0.97 |
| Late ankle RMS torque (N·m) | 5.67 | 4.34 | 4.23 |
| Late ankle signed work (J) | −0.354 | −0.127 | −0.141 |
| Peak vertical force per stance (N) | 251 | 260 | 260 |
| Stance knee RMS torque (N·m) | 3.65 | 3.78 | 3.73 |
| Swing peak absolute knee torque (N·m) | 5.55 | 5.95 | 5.94 |
| Whole-body CoM vertical excursion (mm) | 29.2 | 29.6 | 28.6 |
| Peak toe flexion per stride (°) | 0 | 12.2 | 10.2 |
| Peak / toe-off spring energy (mJ) | 0 / 0 | 8.26 / 8.00 | 5.80 / 5.65 |

**Timing matters.** BirdBot's distal tendon returned energy during the last
18% of stance. Dodo still has nearly all its peak toe spring energy at the
4 N unloading threshold. Most unloading follows in swing. The rigid ankle
also absorbs more net mechanical work late in stance. These findings favour
testing hinge placement over increasing spring stiffness. Whole-stance
braking and propulsion nearly balance, as expected at steady speed.
Neither knee torque nor impact peaks improved. A toe-angle trigger for a
knee clutch would need separate timing and load tests.

## Checks and reproduction

Run `.venv/bin/python simulation/analysis/gait_v7.py --record` from the
repo root. Omit `--record` to reanalyse cached 500 Hz signals in
`simulation/results/local/gait_v7/`. [Per-seed metrics](v7_gait.json) ·
[Phase curves](v7_gait_phase.csv) · [Code](../analysis/gait_v7.py).

* Discard the first 2 s. Transform contact forces into world coordinates,
  project horizontal components onto forward and left, sum by foot.
  Pressure centre = vertical-force-weighted contact position, relative
  to the ankle along heading, not relative to the toe. Late values are
  force-weighted through time. Toe share is an impulse ratio, not contact time.
* Detect stance at 4 N, bridge gaps ≤20 ms, reject short events (<150 ms)
  and incomplete strides. Both legs contribute 339 complete strides per
  condition. Average per seed before averaging seeds. For plots only,
  resample stance and swing separately to 140 and 60 points. Ignore CoP
  below 4 N. Mechanical power is actuator torque × powered joint velocity;
  spring energy is ½kθ². The 2 ms force peaks depend on the contact model.
* Across 40 episodes the largest mean vertical-force error versus 86.98 N
  weight was 0.28%. Ankle drum collision proxies briefly touched the floor
  (up to 187 N, only 0.32% of vertical impulse on average for pliant).
  In 16 additional-control episodes included in those 40, disabling only
  drum-floor contact changed mean speed by <0.0001 m/s and late ankle RMS
  torque by <0.005 N·m. Check physical drum clearance before hardware tests.
