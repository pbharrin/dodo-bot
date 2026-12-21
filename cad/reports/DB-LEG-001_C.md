# DB-LEG-001 C — left leg motion and clearance

[Editable mechanism](../source/DB-LEG-001_C.sc) · [Rest STEP](../assemblies/DB-LEG-001_C.step) · [Rev B](DB-LEG-001_B.md)

![Forward command, pelvis fixed, two seconds at 25 frames/s](DB-LEG-001_C.gif)

## Play the mechanism

In SolidCraft, select the **Forward**, **Reverse**, **Sidestep** or
**Turn** motion study and scrub steps 0–100. Each step is 20 ms. The
pelvis is grounded. **Rest** zeros all six joints. The six **Sweep**
studies drive one joint at a time from its v6 lower to upper limit,
one degree per step. They deliberately go into collisions. Do not use
these limits for hardware homing.

The five powered axes use right-handed Z, X, Y, Y, Y rotations; toe
uses Y. Zero is the CAD rest pose, already including +25°, −40°, +15°.
Each drum, its sliders and adjusters follow the downstream link.
The input drums and bearing envelopes stay with their motor plates;
rope, motor spin and internal bearing motion are not simulated.
The six point pivots and screening script are specific to 165/165 mm.
Re-establish them after any link-length or hip-offset edit.

## Results

Rev B showed pitch plate / thigh interference and contact between the
hip pitch and knee motors. At +21.43° hip pitch alone these overlaps
were 3.12 and 229.92 mm³. Rev C moves the knee motor from 48° to 55°
forward of vertical about the knee axis, preserving 77.125 mm centers,
and reduces the folded thigh crown height from 13 to 9 mm.

All 404 synchronized left-leg samples passed the revised mesh screen.
Exact SolidCraft interference checks at each clip's maximum hip pitch
(Forward 9, other clips 65) also found no overlap. The closest non-toe
moving surfaces flagged by the screen were input drum and output lip;
at Forward 66 the exact ankle gap was 0.625 mm and toe pin clearance
0.20 mm radial. These are nominal gaps, without tolerances or deflection.

| Joint | Combined replay min…max, ° | First isolated interference from zero, ° | First interfering parts |
|---|---:|---:|---|
| Hip yaw | −9.12…+8.35 | −27 | Yaw terminal / thigh |
| Hip roll | −9.33…+4.64 | +19 | Yaw driver / thigh |
| Hip pitch | −2.87…+21.43 | −47 / +29 | Pitch plate / thigh; pitch motor / knee motor |
| Knee | −23.06…+10.32 | −34 | Thigh / shank |
| Ankle | −25.07…+16.78 | None through ±60 | — |
| Toe | Fixed at 0 | None from −35 to 0 | — |

All five first interference samples were confirmed by positive exact
solid intersection volume. These are samples, not continuous limits.
Isolated limits do not define a safe set of joint combinations.

## Reproduction

From the repo root with the simulation training dependencies installed:

```sh
.venv/bin/python cad/source/leg_motion.py "$TMPDIR/dodo-replay"
solidcraft-cli export-snapshot cad/source/DB-LEG-001_C.sc --out "$TMPDIR/legC.json" --tolerance 0.035
uv run cad/source/leg_sweep.py "$TMPDIR/legC.json" cad/source/DB-LEG-001_C.sc
```

[Replay script](../source/leg_motion.py) produces the four `motion.study`
commands in `walking.json`. It uses `stage2_com`, original v6 dynamics,
seed 0, no pushes, 2 ms solver steps and actual joint positions at
2–4 s. Commands are +0.30 and −0.10 m/s longitudinal, +0.10 m/s
lateral and +0.50 rad/s turn. The trained model has no passive toe.

[Mesh screen](../source/leg_sweep.py) reads the saved studies, transforms
all seven rigid groups, and tests moving pairs with Coal. It skips only
same-link pairs and the ten concentric race OD / drum seats, whose
relative rotation preserves fit. SolidCraft's built-in motion check
reported contact at the fitted seats and exhausted its intersection
budget; it is not the basis for the 404-frame result. The independent
transforms matched SolidCraft's six moving link landmarks to 0.001 mm
at [4, −5, 10, −12, 7, −16]°. All 208 body centers returned to zero-pose
locations. Rest: 208 closed solids, zero overlaps, no skipped pairs.
STEP reimport: 208 valid single-shell solids.

The next dynamics test needs the revised two-leg geometry, mass and
inertia, actuator limits, toe and torso. Evaluate the existing controller
there before deciding whether to retrain. This single-leg screen does not
check the other leg, torso, ground, cable routing, pushes or balance.
