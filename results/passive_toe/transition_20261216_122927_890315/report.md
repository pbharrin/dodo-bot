# V6 foot comparison
MuJoCo 3.17.0, 1 ms implicitfast step, 20 solver iterations. Parameters in config.json.
Matched home pose, initial horizontal velocity noise (m/s per axis) and disturbances by trial. Shared outer PD with static gravity preload. No learned policy. The split also changes inertia and contact geometry.
Push at 1 s for 150 ms, random horizontal direction and 0.5–1.5 times nominal N. Shift uses a 0.5 Hz hip roll. Transition shifts then flexes the swing leg at 2 s, alternating sides across trials.
Fall = torso below 250 mm or tilted beyond 45°. Success requires no fall and at least 250 ms continuous swing clearance above 2 mm with <1 N swing and >80% weight on stance. This measures brief liftoff, not sustained walking.
Trial means through fall or timeout. Peak is maximum absolute torque across motors per trial, RMS pools motors and time. Copper W sums R·(torque / (8 × efficiency × Kt))² across motors. Assumed effective resistance, torque constant and efficiency are illustrative.
Slip integrates load-weighted tangential contact speed. CoP uses normal loads. Rigid toe load assigns contacts in the front 50 mm to the toe. Stored and returned J sum rises and drops of elastic energy, including energy subsequently dissipated. Trace plots show trial 0 at 100 Hz.

| Test | Model | Fall % | Success % | Peak Nm | RMS Nm | Copper W | Slip mm | Peak ° | Stored J | Returned J | Rear N | Toe N |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| transition | rigid | 0.0 | 100.0 | 5.287 | 1.178 | 2.381 | 12.26 | 0 | 0 | 0 | 44.18 | 22.92 |
| transition | k0.8_b0.04 | 0.0 | 100.0 | 5.352 | 1.18 | 2.389 | 10.67 | 0.9894 | 0.0005289 | 0.0004694 | 61.52 | 5.578 |

![transition](transition.png)
