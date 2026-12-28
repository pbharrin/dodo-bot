# Dodo v7 — battery power baselines

The floating robot held a two-foot stance and performed repeated 38 mm
knee bends in MuJoCo. **Walking power is still unknown.** These trials
exclude weight transfer to one foot, leg swing, impacts and recovery.
Keep the 750–900 g allowance until those loads have been evaluated.

![Three cycles of knee bends, DC power and current](v7_energy.png)

## Results at 22.2 V

Default 8.867 kg robot, 825 g battery envelope, no credit for returned
DC energy. After 2 s of settling, each row covers 10 s (5,000 samples).
Peaks are 2 ms samples, not PWM or inrush currents.

| Trial | Mean W | Peak W | Mean / peak DC A | Copper W | Surplus braking DC W, mean |
|---|---:|---:|---:|---:|---:|
| Stand | 14.16 | 15.20 | 0.64 / 0.68 | 1.79 | 0 |
| 0.5 Hz | 16.67 | 25.08 | 0.75 / 1.13 | 3.30 | 0 |
| 1 Hz | 18.23 | 34.36 | 0.82 / 1.55 | 3.49 | 0.60 |
| 1.5 Hz | 20.47 | 46.37 | 0.92 / 2.09 | 3.89 | 1.52 |

At 1.5 Hz, positive mechanical output averaged 4.89 W, braking absorbed
4.22 W, transmission loss was 1.50 W and total inverter load was 8.47 W
including idle. The knees accounted for 3.62 of 3.89 W of copper heat.
Left knee Iq peaked at 7.12 A; that is not pack current. Surplus DC
peaked at 7.47 W. Perfect sharing between drives and auxiliary loads
without charging the pack would reduce the average from 20.47 to 18.95 W.
Actual brake handling and pack charge acceptance are unverified.

### Pack and print mass sensitivity

Each row uses its own rebuilt inertia model. Capacity is a planning
assumption. Times extrapolate only the 1.5 Hz two-foot exercise, with
20% energy held back. The controller and winding temperature are fixed.

| Prints / pack | Mass kg | Stand W | 1.5 Hz mean / peak W | Assumed Wh | Exercise minutes |
|---|---:|---:|---:|---:|---:|
| Target / 750 g | 8.792 | 14.10 | 20.33 / 45.94 | 111 | 262 |
| Target / 900 g | 8.942 | 14.21 | 20.61 / 46.81 | 133.2 | 310 |
| Heavy / 900 g | 9.785 | 14.67 | 21.85 / 50.26 | 133.2 | 293 |

For **30 minutes of walking**, whole-robot mean battery power must stay
below 177.6 W (111 Wh) or 213.12 W (133.2 Wh) with that reserve.
Use `60 × nominal Wh × 0.8 / average W` for minutes. The default JSON
applies both hypothetical capacities to the same 825 g trace. The table
above pairs capacities with the separate mass runs instead.

## What drives uncertainty

The controller budget assumes **2 W at the board, 2.2 W at the 6S pack
including buck losses**. [Jeff Geerling's UNO Q benchmarks](https://github.com/geerlingguy/sbc-reviews/issues/83)
used a 2 GB board with a USB-C adapter and SSH over Wi-Fi. The summary
lists 0.5 W idle at the wall, 1.9 W matrix stress, 2.5 W Geekbench
multicore and 3.5 W HPL. An [earlier comment](https://github.com/geerlingguy/sbc-reviews/issues/83#issuecomment-3447737369)
notes 2.9 W idle with the LED heartbeat. These are workload-specific
readings, not an average at Dodo's buck input. Measure that input with
the 50 Hz policy, CAN traffic and logging active.

Add 2 W peripherals at 90% efficiency and 0.75 W idle per drive for
11.92 W before motion or holding torque. Keeping controller power fixed,
1 W peripherals and 0.4 W idle per drive give 16.12 W in the fast trial;
3 W peripherals and 1.5 W idle give 28.58 W.
This is a sensitivity sweep, not confidence bounds. Measure the powered
controller and idle drives at the DC input, then log voltage and current
under load. Recheck cold winding resistance on intact motors.

Cold equivalent phase resistance 80 mΩ is provisional. Driver conduction
uses an assumed additional 20 mΩ per phase. The model omits speed-dependent
iron and switching losses, thermal drift, voltage sag and battery internal
losses. The drive switches efficiency convention with velocity direction;
near-zero motion can change estimated holding current. Treat small
differences between configurations cautiously.

## Method and reproduction

The test controller estimates static gravity torques from equal vertical
foot reactions and applies position feedback at 50 Hz. There is no
external support or prescribed base motion. The 500 Hz [drive](v7_drive.md)
uses zero command delay here. All 16 trials retained bilateral heel
contact and passed posture, duration, overspeed and solver checks.

For each joint, signed mechanical power is torque times angular speed,
shaft power is `Kt × Iq × ratio × angular speed`, and copper heat is
`1.5 × Iq² × Rphase`. Transmission loss is shaft minus joint power.
Add copper and inverter loss to shaft power once. Surplus negative DC
after local losses is available for recovery. Default recovery and pack
charge limit are zero. Each tick checks conservation including discarded
braking energy. The [monitor](../analysis/actuator_power.py) accepts
consecutive `Drive.step` samples, including future walking traces.

```sh
uv run simulation/analysis/check_power.py
uv run simulation/analysis/evaluate_v7.py --json simulation/reports/v7_energy.json --plot simulation/reports/v7_energy.png
uv run simulation/models/build_model_v7.py --profile heavy --battery-g 900 --out simulation/results/local/heavy
uv run simulation/analysis/evaluate_v7.py --model-dir simulation/results/local/heavy
```

Repeat the last two commands with `--profile target` and 750 or 900 g
in separate output folders. [Full default per-joint results](v7_energy.json).
