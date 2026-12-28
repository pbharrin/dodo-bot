# Phase 4 — stage2_com on the CAD robot

**Retrain before relying on forward walking.** The frozen v6 actor completes
18/18 nominal v6 trials but only 13/18 on v7. Completion means staying up,
not following the command. No GPU or training was used.

[Slow forward, seed 2, first 6 s](v7_slow.gif) · [0.30 m/s failure, seed 0](v7_forward.gif) ·
[Paired results](v7_replay.json) · [Slow trials](v7_slow.json)

| Command | v7 completed (10 s) | Mean achieved in completed trials | Mean battery W |
|---|---:|---|---:|
| Stand | 3/3 | negligible drift | 15.4 |
| March in place | 3/3 | 0.026 m/s forward drift | 33.6 |
| Forward 0.30 m/s | 0/3 | tilt at 1.22–1.52 s | — |
| Reverse −0.10 m/s | 3/3 | −0.050 m/s | 34.2 |
| Side 0.10 m/s | 2/3 | 0.046 m/s | 33.2 |
| Turn 0.50 rad/s | 2/3 | 0.458 rad/s | 37.4 |

Both completed turns registered inter-leg proxy contacts (43 and 83
physics ticks). Two fast forward failures also had contacts; one had
none. Check the trajectories against detailed CAD before drawing a
mechanical conclusion. Simplified proxies do not establish physical fit.

## Forward speed and sensitivity

Five starts per speed, 20 s, no pushes: 3/5 at 0.10 m/s, 1/5 at 0.15,
0/5 at 0.20. At 0.10 the two falls occurred at 1.48 and 8.94 s. With
the saved policy's random pushes enabled, 2/5 completed. At 6 and 12 N·m
the unpushed 0.10 m/s result stayed 3/5. At 0.30 m/s neither 15 N·m
requested nor 10 ms delay at 10 N·m rescued a start (three each).
An 8 N·m/10 ms combined test completed 12/18 across the six commands.
The current envelope still applies to raised torque caps.

The three completed slow runs averaged 0.126 m/s forward, 0.018 m/s
rightward drift and −0.020 rad/s yaw. At 50 Hz the minimum point across
heel and toe reached peak heights of 17–18 mm left and 13–15 mm right.
No inter-leg proxy contacts occurred in these runs. Contact transitions
include chatter, not necessarily distinct steps.

After excluding the first 2 s of each completed slow trial, the 54 s
combined sample averaged **34.7 W** including 12.2 W winding loss.
Largest 2 ms draw was 94.5 W (4.26 A at 22.2 V); right knee reached
10 N·m. At that average, half an hour would consume 17.4 Wh. This is
survivor-only extrapolation on the 825 g pack model, not a runtime
qualification. See [electrical assumptions](v7_energy_budget.md).

## Reproduce

From the repository root in the local training environment:

```sh
.venv/bin/python simulation/analysis/replay_v7.py --gif simulation/reports/v7_forward.gif
.venv/bin/python simulation/analysis/replay_v7.py --skip-v6 --tasks forward --forward .1 --seeds 5 --seconds 20 --gif-seed 2 --gif simulation/reports/v7_slow.gif --out simulation/reports/v7_slow.json
```

Use a separate `--out` for each sensitivity run. Change `--forward`,
`--torque`, `--latency` (ms) or `--pushes` as above. The first run
uses seeds 0–2, matched initial noise, yaw, phase, encoder offsets and
sensor noise; no pushes. Both models use 2 ms substeps and the same
50 Hz filtered actor. V6 uses the original full solver and v7 uses its
implicit drive settings. Only powered joint positions and velocities
enter the actor; contact metrics combine heels and toes. Terminate at
up-vector Z below 0.7 or base height below 0.25 m. Velocities use
heading-relative displacement after 2 s. These are small diagnostic
samples, not estimates of reliability.
