# DB-BOT-001 A — whole robot mass budget

[Assembly](DB-BOT-001_A.md) · [Calculator](../source/robot_mass.py) · [Measured inputs](../actuator_assumptions.md)

Plan around **9.64–9.79 kg** for the four-wall build.
The 750–900 g battery replaces the original 450 g placeholder. The
optimized mass target is about 8.5 kg. These are scenarios, not
confidence limits. Neither print
recipe is strength-qualified. No head, tail, additional body shell or
payload is included.

| Both sides combined | g | Basis |
|---|---:|---|
| Ten LA8308 motors | 3,550 | Measured 355 each |
| Ten XDrive Mini assemblies | 680 | Measured 68 each including four driver screws; no credit for removing terminals |
| Main bearings | 610 | 20 × 23 g (40×50×6) + 10 × 15 g (15×28×7), measured |
| Slider bearings | 60 | 10 × 6 g (four 3×10×4 bearings weighed together) |
| Brace bolts and locknuts | 268 | 10 × 26 g measured sets plus ~8 g for eight M4×80 instead of M4×70 |
| Small drum screws | 140 | Per drive: 12 g for four M3×45 and 2 g for four rotor screws, measured |
| Motor mounting hardware | 90 | 10 × 9 g (four M4×12 screws with washers weighed together) |
| Remaining metal hardware | 54 | 26 CAD envelopes × 7.85 g/cm³; includes toe pins, adjusters and cowl screws |
| Cord, inserts and magnets | 60 | Allowance, 6 per drive |
| Battery | 750–900 | 30-minute walking target; pack not selected |
| Controller and power distribution | 180 | Allowance only |
| Wiring, connectors and straps | 250 | Allowance only |
| Soles and bumpers | 100 | Allowance only |
| **Before printed structure** | **6,792–6,942** | |

For 30 minutes with 20% energy reserved, allowable average battery
power is 1.6 times nominal Wh: 111 Wh supports 177.6 W, and 133.2 Wh
supports 213.1 W. These are budgets, not predictions. Include the
computer, peripherals and conversion losses in battery-side power.
Verify peak current, voltage and actual pack fit separately.

Replacing simplified CAD hardware with bench measurements reduces the
metal hardware estimate from 706 to 552 g. Bearings total 670 g
against the original 400 g goal. Brace, motor and drum hardware alone
use 498 g against the 450 g hardware goal. With these bearings, current
hardware estimates and 2,000 g of prints, expect **8.79–8.94 kg**.
The original 8.42–8.57 kg target requires another 372 g of savings.

## PETG parts, total grams for the listed quantity

| Part | Qty | 2 walls / 15% | 4 walls / 30% |
|---|---:|---:|---:|
| Yaw baseplate | 2 | 130 | 195 |
| Magnet holder | 10 | 23 | 29 |
| Small drum | 10 | 97 | 137 |
| Brace | 10 | 151 | 220 |
| Slider pair | 10 | 47 | 64 |
| Yaw drum / roll carrier | 2 | 241 | 374 |
| Roll drum / pitch carrier | 2 | 252 | 389 |
| Hip pitch drum / thigh | 2 | 235 | 359 |
| Knee drum / shank | 2 | 232 | 355 |
| Ankle drum / foot | 2 | 177 | 268 |
| Passive toe | 2 | 36 | 52 |
| Deck | 1 | 154 | 220 |
| Cover | 1 | 138 | 182 |
| **All 66 printed parts, before rounding** | | **1,912** | **2,844** |
| **Robot with 750 g pack** | | **8,704** | **9,636** |
| **Robot with 900 g pack** | | **8,854** | **9,786** |

The bench drum weighs 23 g reinforced, or 25 g mounted. Subtracting
12 g of reinforcement leaves 11 g of plastic. Substituting 110 g for
the ten sliced drums gives 8.72–8.87 / 9.61–9.76 kg. Keep the slice
figures above until the print recipe and geometry are matched.

As a reference, solid CAD volumes give 4.71 kg of PETG or 11.50–11.65 kg
total. The ten integrated drum/carrier parts alone weigh 1.14–1.74 kg
as sliced. A 20% cut to their **printed mass** saves 228–349 g. Keep
distal mass in mind: a gram removed from a swinging foot matters more
for hip inertia than a gram removed from the torso.

Approximate moving mass per leg is 2.98 / 3.34 kg, leaving 2.75–2.90 / 2.95–3.10 kg
on the fixed side. Split at the yaw output: the drum, sliders, adjusters
and everything downstream move, including half the sole allowance.
Charge all yaw bearing sets and miscellaneous consumables to the base
and all harness mass to the torso for this bookkeeping split. Actual
wires move too. Do not use this split as a link inertia model.

## Reproduce and refine

Run `uv run cad/source/robot_mass.py` on macOS with `solidcraft-cli` and
Bambu Studio installed. The calculation uses SolidCraft volume checks
and 14 representative STLs per scenario. Mirror copies use the same
slice weight. Bambu Studio 02.09.02.65, P2S 0.4 nozzle, 0.20 mm Standard,
Generic PETG 1.27 g/cm³, five top and three bottom layers. Only wall
count and sparse infill change between profiles. No brim or supports.
Drum axes vertical except the ankle/foot, sole down; cover inverted.
The slices estimate retained mass, not ready-to-print jobs. Orientation,
part splits, added wiring features and unresolved grooves can change it.

All bearing sizes and motor mounting sets now use measured masses.
A 10 g per-drive correction shifts the robot by 100 g. Weigh the
actual battery and harness when chosen, and subtract the net terminal
mass only after weighing the replacement leads and strain relief.
