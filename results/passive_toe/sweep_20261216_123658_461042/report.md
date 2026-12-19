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
| transition | k0.4_b0.01 | 0.0 | 100.0 | 5.362 | 1.181 | 2.394 | 10.7 | 1.064 | 0.0003294 | 0.0002954 | 61.62 | 5.477 |
| transition | k0.4_b0.02 | 0.0 | 100.0 | 5.351 | 1.18 | 2.391 | 10.68 | 1.066 | 0.0003159 | 0.0002819 | 61.62 | 5.478 |
| transition | k0.4_b0.04 | 0.0 | 100.0 | 5.36 | 1.18 | 2.392 | 10.69 | 1.067 | 0.0002994 | 0.0002654 | 61.62 | 5.479 |
| transition | k0.4_b0.08 | 0.0 | 100.0 | 5.376 | 1.18 | 2.392 | 10.66 | 1.067 | 0.000275 | 0.000241 | 61.62 | 5.483 |
| transition | k0.8_b0.01 | 0.0 | 100.0 | 5.365 | 1.181 | 2.394 | 10.7 | 0.9869 | 0.000587 | 0.0005275 | 61.52 | 5.576 |
| transition | k0.8_b0.02 | 0.0 | 100.0 | 5.373 | 1.181 | 2.394 | 10.7 | 0.9876 | 0.0005687 | 0.0005092 | 61.52 | 5.577 |
| transition | k0.8_b0.04 | 0.0 | 100.0 | 5.352 | 1.18 | 2.39 | 10.66 | 0.9894 | 0.0005291 | 0.0004697 | 61.52 | 5.579 |
| transition | k0.8_b0.08 | 0.0 | 100.0 | 5.365 | 1.18 | 2.393 | 10.68 | 0.9909 | 0.000494 | 0.0004345 | 61.52 | 5.582 |
| transition | k1.6_b0.01 | 0.0 | 100.0 | 5.356 | 1.181 | 2.393 | 10.66 | 0.9306 | 0.0009432 | 0.0008494 | 61.36 | 5.745 |
| transition | k1.6_b0.02 | 0.0 | 100.0 | 5.355 | 1.18 | 2.392 | 10.65 | 0.8706 | 0.0008662 | 0.0007723 | 61.36 | 5.744 |
| transition | k1.6_b0.04 | 0.0 | 100.0 | 5.346 | 1.18 | 2.389 | 10.64 | 0.8718 | 0.0008543 | 0.0007605 | 61.36 | 5.745 |
| transition | k1.6_b0.08 | 0.0 | 100.0 | 5.358 | 1.18 | 2.391 | 10.65 | 0.8741 | 0.000823 | 0.0007291 | 61.35 | 5.747 |
| transition | k3.2_b0.01 | 0.0 | 100.0 | 5.37 | 1.181 | 2.395 | 10.67 | 0.7566 | 0.001379 | 0.001252 | 61.11 | 5.992 |
| transition | k3.2_b0.02 | 0.0 | 100.0 | 5.362 | 1.181 | 2.393 | 10.66 | 0.7388 | 0.001301 | 0.001173 | 61.11 | 5.996 |
| transition | k3.2_b0.04 | 0.0 | 100.0 | 5.37 | 1.181 | 2.394 | 10.67 | 0.8046 | 0.001332 | 0.001204 | 61.1 | 5.997 |
| transition | k3.2_b0.08 | 0.0 | 100.0 | 5.386 | 1.18 | 2.392 | 10.64 | 0.7222 | 0.001202 | 0.001075 | 61.1 | 5.997 |
| transition | k6.4_b0.01 | 0.0 | 100.0 | 5.357 | 1.18 | 2.391 | 10.65 | 0.6767 | 0.001876 | 0.001732 | 60.78 | 6.324 |
| transition | k6.4_b0.02 | 0.0 | 100.0 | 5.361 | 1.18 | 2.391 | 10.66 | 0.6592 | 0.001772 | 0.001628 | 60.78 | 6.322 |
| transition | k6.4_b0.04 | 0.0 | 100.0 | 5.384 | 1.181 | 2.394 | 10.67 | 0.6441 | 0.001735 | 0.001591 | 60.78 | 6.325 |
| transition | k6.4_b0.08 | 0.0 | 100.0 | 5.37 | 1.18 | 2.392 | 10.66 | 0.611 | 0.001656 | 0.001512 | 60.77 | 6.327 |
| transition | k12.8_b0.01 | 0.0 | 100.0 | 5.349 | 1.18 | 2.39 | 10.63 | 0.4736 | 0.002207 | 0.002072 | 60.41 | 6.692 |
| transition | k12.8_b0.02 | 0.0 | 100.0 | 5.372 | 1.18 | 2.392 | 10.67 | 0.5624 | 0.002292 | 0.002158 | 60.4 | 6.696 |
| transition | k12.8_b0.04 | 0.0 | 100.0 | 5.367 | 1.18 | 2.39 | 10.66 | 0.5372 | 0.002152 | 0.002018 | 60.4 | 6.696 |
| transition | k12.8_b0.08 | 0.0 | 100.0 | 5.378 | 1.18 | 2.391 | 10.67 | 0.5079 | 0.002064 | 0.001929 | 60.4 | 6.7 |

![transition](transition.png)

![Grid](transition_grid.png)
