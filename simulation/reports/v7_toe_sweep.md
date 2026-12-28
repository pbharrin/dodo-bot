# Dodo v7 passive toe sweep

**Retain 0.35 N·m/rad and 0.025 N·m·s/rad for the first prototype.**
The best validated alternative within travel saved only 0.23% per kilometre
while drawing slightly more power. This difference is too small to drive a
hardware change given the provisional [electrical model](v7_energy_budget.md).

![Forward energy and travel](v7_toe_sweep.png)

Both hinges use the same coefficients. Native MuJoCo, nominal v7, zero
latency, 10 N·m cap, flat ground, frozen `v7_warp_150m`. Each setting
replays identical perturbations. The [screen](v7_toe_grid.json) used 36
pairs × seeds 0 and 5 × pushes off/on, 10 seconds each at 0.30 m/s.
All 144 finished. The lowest energy cost was at the softest corner,
so validation included a softer point outside the grid.

## Fresh-seed validation

[Raw results](v7_toe_validation.json). Each pair ran 16 forward trials
(seeds 20–27, pushes off/on, 20 seconds), plus four pushed trials each of
slow forward, sideways, reverse, turning and standing (seeds 28–31, 15 seconds).
All 180 finished without falls or motor overspeed. Pushes add a horizontal
velocity change of 0.05–0.35 m/s every 3–8 seconds.

| Stiffness | Damping | Forward m/s | W | Wh/km | Max flex | Trials ≥35° |
|---:|---:|---:|---:|---:|---:|---:|
| 0.350 | 0.0250 | 0.2848 | 37.967 | 37.032 | 29.6° | 0 |
| 0.150 | 0.0150 | 0.2856 | 37.985 | 36.948 | 30.2° | 0 |
| 0.050 | 0.0080 | 0.2867 | 38.034 | 36.854 | 38.8° | 1 |
| 0.050 | 0.0030 | 0.2873 | 38.067 | 36.805 | 38.3° | 1 |
| 0.025 | 0.0015 | 0.2877 | 38.089 | 36.778 | 38.8° | 2 |

Speed, power and energy use forward trials after the first two seconds.
Wh/km = mean W / (3.6 × mean forward m/s). Flex is the maximum over
both toes at 500 Hz including startup and all commands. MuJoCo limits are
compliant: treat travel beyond 35° as a potential hard-stop impact, not
available mechanical travel. All excursions occurred during pushed forward
trials. No physical impact force was measured.

All five settings registered proxy contacts in pushed forward seeds 20 and
27 and turning seeds 29 and 31. Prioritize these for detailed CAD replay.
The search compares settings for one controller, not independently retrained
policies. The shorter screening and longer validation sets are not interchangeable.

```sh
.venv/bin/python simulation/analysis/sweep_v7_toes.py
.venv/bin/python simulation/analysis/sweep_v7_toes.py --validate .05,.003 .05,.008 .15,.015 .025,.0015
.venv/bin/python simulation/analysis/sweep_v7_toes.py --plot
```
