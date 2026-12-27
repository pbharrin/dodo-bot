# Actuator cartridge: design assumptions

Status: agreed inputs, recorded 2026-12-16 and updated the same day with measured motor height, magnet position and insert size. See the [first knee cartridge study](reports/DB-KNE-001_A.md) for provisional geometry. The machine-readable copy is [`source/actuator_assumptions.json`](source/actuator_assumptions.json). Dimensions are in mm.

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
| Mounting face to rotor top | 28.5 (reference CAD said 43.45) | measured |
| Mounting holes | 4× M4×12 with 1 mm washers on a 40 mm circle, at 45° | tested / decision |
| Rotor face holes (small drum) | Flange directly against rotor, 4× M3×10 countersunk on a 31 mm circle | bench confirmed; circle from reference CAD |

### v7 motor dynamics

User-supplied motor data summary, pending bench verification. Bare rotor
inertia is 0.00026 kg·m² (sweep 0.00023–0.00029). For a rigid capstan,
use `armature = Jr × ratio²` on the ten powered hinges only. At 8.4375:1
this gives 0.01851 kg·m² per joint before input drum hardware. Do not
also reflect the rotor if its spin is modeled explicitly.

Use 0.0919 N·m/A for the ODrive-style q-axis estimate (8.27/90).
The ideal SI conversion 60/(2π × 90) gives 0.1061 N·m/A. Confirm the
Mini's current convention before comparing them; the difference is not
a measured loss. Reported shaft figures are 2.0–2.3 N·m at 22 A
continuous and 3.7–4.8 N·m at 40–45 A burst. Cooling, burst duration
and installed drive limits remain unverified.

**Provisional winding resistance:** 160 mΩ line-to-line (A–B only,
temperature unrecorded) on the damaged motor. Use 80 mΩ per phase in
an equivalent wye model. For balanced sinusoidal currents with zero
d-axis current and peak-amplitude Iq, copper loss is 0.12 × Iq² W.
Check all three pairs on both replacement motors at a recorded cold
temperature before adopting a nominal value.

## Driver: MKS XDrive Mini v1.0 (×10)

| Item | Value | Confidence |
| --- | --- | --- |
| Mass with 4× M3×20 screws | 68 g | measured |
| Board outline | 63.0 × 58.2 × 1.5 | reference CAD |
| Mounting holes | 6× Ø3.4 at x = ±28.3, y = −25.9 / +1.8 / +25.9; four corner holes used | tested |
| Height with screw terminals | 26.6 | reference CAD |
| Lower plate | 63 × 58.2 × 1.5 heat sink, 3 mm below the board, with a Ø10 hole for the encoder; it sits against the printed plate | user / reference CAD |
| Encoder | AS5047P at the board centre, on the motor axis | tested |
| Power terminals | MKDS5 on one edge, 22.1 high, wires leave away from the board | reference CAD |

The phase wires (A, B, C) loop in a half circle around the plate edge from the driver to the motor. The plate needs a notch for them, and the frame must leave room for the loop.

## Base plate interface (from the user's tested plate)

- The motor is on one face of the plate and the driver on the other. The magnet sits in a Ø27 centre hole, facing the encoder chip.
- The jig drawing uses Ø5.5 holes, but the motor takes **M4×12 with 1 mm washers**. This leaves 11 mm beyond the washer, before subtracting the plate seat. Rev F uses Ø4.5 clearance and Ø9.5 × 4.4 driver-side counterbores for assumed Ø9 washers, leaving 7.4 mm screw reach into the motor.
- The motor mounting lugs are about 7 mm thick. On the bench an M4×20 seated directly against the motor face cleared the windings and rotor. Free space past the lug is not additional thread engagement.
- **Brass heat-set inserts** replace the tested M3 nut traps for the driver.
- **Driver screw reach:** An oversized M3 driver screw damaged a stator
  tooth, not an M4 motor screw. M3×20 describes the weighing setup only.
  Before fitting a motor, check all four screws with the board and actual
  spacers installed. Verify thread engagement and clearance to the blind
  hole bottom; no tip may protrude through the motor-side face.
- **Plate thickness:** the tested plate is 10 mm. It can be thinner everywhere except around the encoder, where the magnet-to-chip distance must stay as tested. To thin that area as well, shorten the magnet tower by the same amount.

The magnet holder (tested) is a Ø25 × 8 body with a Ø19.6 × 2 recess in its base and a Ø6 × 4 tower that carries the Ø8 × 2.5 magnet. The top face of the magnet is **15.5 mm** from the motor's mounting face (measured).

**Resolved:** the tested jig had M3 nuts as spacers between the 10 mm plate and the driver, because the magnet touched the encoder. The 10 mm plate was for the test jig only. For the robot, we choose the plate thickness and the driver standoff height, then print a magnet holder to match. A new holder takes minutes to print.

Rule for the robot plate:
- The driver sits on standoff bosses printed into the plate, with heat-set inserts.
- The standoff height is set so the magnet face sits **1.5 mm** from the encoder chip. That's a nominal target inside the AS5047P's working air gap; confirm it on the bench.
- To adjust the gap, change the magnet tower length, not the plate.

The heat sink faces the plate across the standoff gap. Make the plate under the driver from PETG rather than PLA, and leave the gap open for airflow.

## Capstan: copy the Aaed Musa reference, no scaling

Reference: [aaedmusa/Capstan-Drive @ 9c032fe](https://github.com/aaedmusa/Capstan-Drive/tree/9c032fe83c1d9f3edaa0a6492fcbc8ce92e62ecf), `Small_Drum.stp`, `Big_Drum.stp`, `Brace.stp`, `Slider.stp`. Rope: Dyneema DM20, Ø2 (decision).

| Item | Value |
| --- | --- |
| Motor axis to output axis | 77.125 |
| Small drum groove crest / root radius | 8.5 / 7.0, pitch 3.5 |
| Small drum internal screws | 4× M3×45, snug and cutting threads directly in plastic; nominal Ø3.0 holes on a 10 mm circle |
| Brace to spindle | 4× M4×70, heads recessed in spindle, locknuts on outer brace face (bench confirmed) |
| Wall between screw hole and groove root | **0.5** |
| Small drum far end | Ø15.15 journal in a 15×28×7 bearing held by the brace |
| Big drum inside wall / groove root / flange radius | 62 / 66.5 / 68 |
| Big drum width | 32.2 |
| Big drum bearings | 2× 40×50×6 on a fixed Ø40 hub |
| Tensioner | Lead-screw sliders, as in the reference |
| Ratio | 8.55 stated by the reference; 7.88 from rope centrelines; measure on the bench |

**Why we don't scale:** the small drum groove root is only 0.5 mm outside the internal M3 screw holes. The v6 simulation's 5 mm input drum can't be built with M3 screws. With Ø2 mm cord, the estimated ratio is 67.5 / 8 = 8.4375:1. Confirm by measuring motor and output rotation under tension.

**Per-joint travel:** the reference gives 120°. We trim each joint's big-drum sector to the travel that walking simulation and hardware calibration show it needs.

## Printing and fasteners

- Printer: Bambu Lab P2S with the standard 0.4 mm nozzle, which is not hardened. A hardened nozzle will be bought before printing PLA-CF.
- Material plan:
  - PLA for fit prototypes, as in the reference
  - PETG for parts near motor or driver heat
  - TPU for soles and bumpers
  - PLA-CF as a later structural option
- Driver mounting only: brass M3 heat-set inserts Ø4.6 × 5.7 long, set in a Ø4.0 hole 6.7 deep (vendor's recommendation). Bosses around inserts are at least Ø8. Choose fasteners by joint; the small-drum reinforcement and brace do not use these inserts. See [Rev E](reports/DB-KNE-001_E.md).
- Copyright: dodo-bot is public, and neither the Capstan-Drive repo nor the MKS repo has a licence file. Their STEP/STL files and the user's derived files are **not** committed here. Only measured dimensions and SHA-256 hashes are recorded (see the JSON).

## Original cartridge estimate

For the integrated robot use the [updated mass budget](reports/robot_mass.md).
The three main bearings weigh 61 g together and the four slider bearings
weigh 6 g, for 67 g per drive. Brace fasteners, drum screws and motor
screws with washers weigh 26 + 14 + 9 = 49 g per standard drive,
exceeding the original 35 g miscellaneous estimate below.

| Item | g | Confidence |
| --- | ---: | --- |
| Motor | 355 | measured |
| Driver with screws | 68 | measured |
| Bearings (2× 40×50×6, 15×28×7, 4× 3×10×4) | 65 | original estimate; now measured at 67 |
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
4. Motor envelope: 90 × 44 → Ø92.53 × 28.5 above the mounting face, plus the magnet holder below it.
5. Hip offsets above.

The offsets alone can be checked first on a Mac in about 4 minutes with `hip_offset_sweep.py` (current policy, not retrained). The mass and drum changes need **retraining on the GPU**. The current policy was trained for a 6.84 kg robot.

## Joint position at startup: homing, no output encoder (decision)

Each motor's AS5047P measures one motor turn, which is about 45° of joint motion at 8:1. That alone doesn't give the joint angle at power-up. We follow other robots built on this design and **home at startup**. Each joint drives slowly to the ends of its capstan travel. A rise in phase current at the driver shows that an end has been hit.

What this means for the CAD:
- Each big-drum sector gets **solid hard stops at both ends of travel**. They must survive repeated homing contact at the homing current limit, and their angles relative to the joint datum must be known.
- There is no second encoder and no reserved space for one.
- The robot must be free to move at startup, for example hanging from its tether or on a stand. We accept this limitation for now.
- Homing can't detect rope slip during operation. A slip is only corrected at the next homing.

## Decided out

- Passive toe (`simulation/models/dodo_v6_passive_toe.xml`): out for now.

## Open items

These don't block drawing the cartridge:
- Motor continuous and peak joint torque against the heavier robot (about 10 kg).
- Battery, UNO Q, IMU and power-distribution envelopes.
- Bench check of the 1.5 mm magnet gap and the homing current threshold.
