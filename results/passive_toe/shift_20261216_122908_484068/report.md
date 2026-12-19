# V6 foot comparison
MuJoCo 3.17.0, 1 ms implicitfast step, 20 solver iterations. Parameters in config.json.
Matched home pose, initial horizontal velocity noise (m/s per axis) and disturbances by trial. Shared outer PD with static gravity preload. No learned policy. The split also changes inertia and contact geometry.
Push at 1 s for 150 ms, random horizontal direction and 0.5–1.5 times nominal N. Shift uses a 0.5 Hz hip roll. Transition shifts then flexes the swing leg at 2 s, alternating sides across trials.
Fall = torso below 250 mm or tilted beyond 45°. Success requires no fall and at least 250 ms continuous swing clearance above 2 mm with <1 N swing and >80% weight on stance. This measures brief liftoff, not sustained walking.
Trial means through fall or timeout. Peak is maximum absolute torque across motors per trial, RMS pools motors and time. Copper W sums R·(torque / (8 × efficiency × Kt))² across motors. Assumed effective resistance, torque constant and efficiency are illustrative.
Slip integrates load-weighted tangential contact speed. CoP uses normal loads. Rigid toe load assigns contacts in the front 50 mm to the toe. Stored and returned J sum rises and drops of elastic energy, including energy subsequently dissipated. Trace plots show trial 0 at 100 Hz.

| Test | Model | Fall % | Success % | Peak Nm | RMS Nm | Copper W | Slip mm | Peak ° | Stored J | Returned J | Rear N | Toe N |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| shift | rigid | 0.0 | — | 2.705 | 0.7409 | 0.9425 | 5.531 | 0 | 0 | 0 | 43.36 | 23.74 |
| shift | k0.8_b0.04 | 0.0 | — | 2.802 | 0.7474 | 0.9589 | 4.834 | 0.7014 | 0.0003961 | 0.0003248 | 61.33 | 5.768 |

![shift](shift.png)
