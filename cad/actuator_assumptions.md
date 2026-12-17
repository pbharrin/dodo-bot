# Actuator cartridge: design assumptions

Status: agreed inputs, recorded 2026-12-16. **No parts drawn yet.** The machine-readable copy is [`source/actuator_assumptions.json`](source/actuator_assumptions.json). Dimensions are in mm.

"Cartridge" means one complete joint actuator: motor, MKS driver, base plate, small and big capstan drums, bearings, tensioner and brace. The same design is reused at all ten joints. Only each joint's big-drum sector (its travel) changes.

Confidence labels:
- **measured**: measured by the user on purchased hardware
- **tested**: from a part the user has printed and run
- **reference CAD**: read from third-party CAD, not yet checked against our parts
- **decision**: chosen by the user
- **estimate**: ours, to be replaced by a measurement

## Motor: Eaglepower LA8308 90 KV (×10)

| Item | Value | Confidence |
| --- | --- | --- |
| Outside diameter | 92.53 | measured |
| Mass | 355 g | measured |
| Mounting face to rotor top | 43.45 | reference CAD |
| Mounting holes | 4× M4 on a 40 mm circle, at 45° | tested |
| Rotor face holes (small drum) | 4× M3 on a 31 mm circle | reference CAD |

## Driver: MKS XDrive Mini v1.0 (×10)

| Item | Value | Confidence |
| --- | --- | --- |
| Mass with 4× M3×20 screws | 68 g | measured |
| Board outline | 63.0 × 58.2 × 1.5 | reference CAD |
| Mounting holes | 6× Ø3.4 at x = ±28.3, y = −25.9 / +1.8 / +25.9; four corner holes used | tested |
| Height with screw terminals | 26.6 (two boards, 3 mm apart) | reference CAD |
| Encoder | AS5047P at the board centre, on the motor axis | tested |
| Power terminals | MKDS5 on one edge, 22.1 high, wires leave away from the board | reference CAD |

The phase wires (A, B, C) loop in a half circle around the plate edge from the driver to the motor. The plate needs a notch for them, and the frame must leave room for the loop.

## Base plate interface (from the user's tested plate)

- The motor is on one face of the plate and the driver on the other. The magnet sits in a Ø27 centre hole, facing the encoder chip.
- The motor holes are drawn 5.5 mm (M5), but the motor actually uses **M4**. New parts get M4 clearance holes (Ø4.5) with Ø8 counterbores on the driver side, so the board sits flat.
- **Brass heat-set inserts** replace the tested M3 nut traps for the driver.
- **Plate thickness:** the tested plate is 10 mm. It can be thinner everywhere except around the encoder, where the magnet-to-chip distance must stay as tested. To thin that area as well, shorten the magnet tower by the same amount.

The magnet holder (tested) is a Ø25 × 8 body with a Ø19.6 × 2 recess in its base and a Ø6 × 4 tower that carries the Ø8 × 2.5 magnet. Using the reference motor model, we estimate the magnet face sits about 8 mm beyond the motor mounting face. This needs measuring.

## Capstan: copy the Aaed Musa reference, no scaling

Reference: [aaedmusa/Capstan-Drive @ 9c032fe](https://github.com/aaedmusa/Capstan-Drive/tree/9c032fe83c1d9f3edaa0a6492fcbc8ce92e62ecf), `Small_Drum.stp`, `Big_Drum.stp`, `Brace.stp`, `Slider.stp`. Rope: Dyneema DM20, Ø2 (decision).

| Item | Value |
| --- | --- |
| Motor axis to output axis | 77.125 |
| Small drum groove crest / root radius | 8.5 / 7.0, pitch 3.5 |
| Small drum internal screws | 4× M3 (Ø3.0 holes) on a 10 mm circle |
| Wall between screw hole and groove root | **0.5** |
| Small drum far end | Ø15.15 journal in a 15×28×7 bearing held by the brace |
| Big drum rope surface / flange radius | 62 / 68 |
| Big drum width | 32.2 |
| Big drum bearings | 2× 40×50×6 on a fixed Ø40 hub |
| Tensioner | Lead-screw sliders, as in the reference |
| Ratio | 8.55 stated by the reference; 7.88 from rope centrelines; measure on the bench |

**Why we don't scale:** the small drum is already at its minimum size. Its groove root is only 0.5 mm outside the internal M3 screw holes. The simulation's 5 mm input drum can't be built with M3 screws. At about 8:1, that fixes the big drum's rope radius at about 62. The only ways to make the cartridge smaller are a lower ratio (less torque) or a different way of fixing the small drum. Neither is planned.

**Per-joint travel:** the reference gives 120°. We trim each joint's big-drum sector to the travel that walking simulation and hardware calibration show it needs.

## Printing and fasteners

- Printer: Bambu Lab P2S with the standard 0.4 mm nozzle, which is not hardened. A hardened nozzle will be bought before printing PLA-CF.
- Material plan:
  - PLA for fit prototypes, as in the reference
  - PETG for parts near motor or driver heat
  - TPU for soles and bumpers
  - PLA-CF as a later structural option
- Fasteners: brass heat-set inserts (M3, plus M4 where needed). **Insert size is still needed** before drawing their holes.
- Copyright: dodo-bot is public, and neither the Capstan-Drive repo nor the MKS repo has a licence file. Their STEP/STL files and the user's derived files are **not** committed here. Only measured dimensions and SHA-256 hashes are recorded (see the JSON).

## Mass: the biggest change from the simulation

| Item | g | Confidence |
| --- | ---: | --- |
| Motor | 355 | measured |
| Driver with screws | 68 | measured |
| Bearings (2× 40×50×6, 15×28×7, 4× 3×10×4) | 65 | estimate |
| Inserts, screws, rope, magnet | 35 | estimate |
| Printed drums, plate, brace, sliders | 230 | estimate |
| Output encoder | 10 | estimate |
| **Cartridge total** | **≈ 760** | estimate |

The simulation allows 450 g per cartridge, and the motor and driver alone weigh 423 g. Ten cartridges at about 760 g raise the robot from 6.84 kg to about 10 kg, roughly 46% more. Joint torques will rise by a similar proportion. The 8 Nm knee, ankle and hip-roll figures in the project plan must be re-derived, and the motor's continuous torque checked against them.

## Hip axis offsets (proposal)

- Roll axis **40 mm below** the yaw axis.
- Pitch axis **40 mm below** the roll axis.
- No sideways or fore/aft offsets: roll axes stay at y = ±100, and pitch centres stay 200 mm apart.

Basis: in the [2026-11-04 hip sweep](../simulation/training/README.md#hip-offset-sweep-2026-11-04), each 40 mm vertical offset tested on its own cost at most 0.3 Nm. Each hip stage holds a 32.2 mm-wide big drum, which needs about this much height. The two offsets together have not been tested. These are study values, to be confirmed once the hip is laid out.

## Simulation update and retraining

All the changes below go into **one** model update, followed by one retraining run:

1. Cartridge mass: 450 → measured/estimated (about 760 g).
2. Knee and ankle motor-to-joint spacing: 48 → 77.125.
3. Drum radii: 40 / 5 → 62 / 7.
4. Motor envelope: 90 × 44 → 92.53 × 43.45.
5. Hip offsets above.

The offsets alone can be checked first on a Mac in about 4 minutes with `hip_offset_sweep.py` (current policy, not retrained). The mass and drum changes need **retraining on the GPU**. The current policy was trained for a 6.84 kg robot.

## Open items

- Heat-set insert dimensions and hole size.
- Output absolute encoder part.
- Measured motor height and magnet face position (to check the reference-CAD values).
- Whether the installed MKS unit uses the lower board shown in the model.
- Motor continuous and peak joint torque against the heavier robot.
- Passive toe (`simulation/models/dodo_v6_passive_toe.xml`, untracked): in or out of the frame.
- Battery, UNO Q, IMU and power-distribution envelopes.
