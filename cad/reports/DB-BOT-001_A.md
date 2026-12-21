# DB-BOT-001 A — bilateral packaging

[Native mechanism](../source/DB-BOT-001_A.sc) · [Rest STEP](../assemblies/DB-BOT-001_A.step) · [Forward replay](DB-BOT-001_A.gif)

![Two Rev D legs and vented electronics deck](DB-BOT-001_A.png)

## Layout and datums

The parent geometry is [left leg D](DB-LEG-001_D.md). The right leg is
an opposite-hand snapshot, independently jointed, not a linked update.
The controller, terminals, motor features and threads on the right are
mirrored envelopes. Check actual purchased parts and connector orientation
before splitting out printable parts.

This design keeps the left hip pitch origin: +X forward, +Y left, +Z up.
The right hip pitch origin is (0, −200, 0) mm. The center plane is
Y = −100. For a centered floor frame add (0, 100, 378.919) mm. Both
soles sit at Z = −378.919. The nominal rest envelope is 255.95 fore-aft
× 445.63 wide × 615.62 high. The upper yaw fasteners alone reach
550.62 above the soles before adding the deck. Height excludes a head
and tail. This supersedes the early 500 mm target for this study.

## Torso

![Equipment spaces through the translucent cover](DB-BOT-001_A_tray.png)

- A 184 × 248 × 10 mm deck seats directly on both fixed yaw braces.
  Eight Ø4.5 clearance holes use their four-bolt patterns. The original
  body names still say M4×70; **use M4×80 for the eight yaw positions**
  in this layout. The timeline extends the shanks 10 mm and raises the
  nuts by 10 mm, leaving 2.1 mm projection. The other braces retain M4×70.
- A central 130 × 54 × 44 battery envelope rests under two straps.
  This placeholder predates the [750–900 g budget](robot_mass.md);
  fit and adjustment travel must be checked with the selected pack.
  The `PackShift` parameter places it along X. Both −12 and +12 mm and
  the restored 0 mm position cleared. At center the cowl gap is 15 mm.
- Each side reserves 100 × 30 × 2 for a board on 7 mm bosses and
  72 × 24 × 22 for components. These are placeholders, not selected
  electronics. The open-bottom cowl has 3 mm nominal walls, top and
  end vents, and four M3×12 screw envelopes. Board and lid retention
  threads/inserts, cable harnesses, connectors, thermal performance and
  deck loading remain to be detailed.
- Both braces contact the deck at zero gap. SolidCraft checked all
  429 bodies at rest with no overlaps or unchecked pairs. The STEP
  reimport contained 429 valid single-shell solids.

## Joint motion

**Forward**, **Reverse**, **Sidestep** and **Turn** in SolidCraft use
the actual ten joint positions from the same [v6 replay](DB-LEG-001_C.md),
with both passive toes held at zero. Pairing is by joint name and
sample time, not by mirroring a left-leg animation. The two six-hinge
chains have positive axes Z, X, Y, Y, Y, Y. Use **Rest** to zero both
legs before a legacy single-leg sweep or the left pitch-nut service pose.
The pelvis is fixed: the animation shows relative motion, not foot
contact with the floor or verified balance.

Reproduction from the repository root:

```sh
.venv/bin/python cad/source/leg_motion.py "$TMPDIR/dodo-pair" --bilateral
solidcraft-cli export-snapshot cad/source/DB-BOT-001_A.sc --out "$TMPDIR/bot.json" --tolerance 0.035
uv run cad/source/robot_sweep.py "$TMPDIR/bot.json" cad/source/DB-BOT-001_A.sc
```

The first command regenerates `walking.json` from the trained policy;
the last reads the saved studies directly. The [screen](../source/robot_sweep.py)
checks moving rigid groups on both sides and against the deck. Fixed
pairs were checked at rest. As in Rev C the coaxial fitted races are
excluded from the mesh screen. The right and left toe pins and knee
bearing centers at Forward 9 match independent kinematics to 0.001 mm.

## Clearance results at 200 mm hip spacing

The initial mirror placed both ankle terminal blocks in the same space
at Forward 63 (0.501 mm³ exact overlap). Rotating the **right ankle
driver** 180° about its encoder axis increased the gap at that frame
to 29.66 mm. The encoder stays centered. Confirm the mounting pattern,
electrical orientation and encoder calibration on the actual board.

All 404 paired samples cleared after this change. SolidCraft confirmed
the limiting pair at each indicated frame and found zero interferences
in those poses. Minimum moving leg to torso clearance was 11.50 mm
between yaw output and deck. At rest the closest legs were 29.80 mm
apart at the knee terminals.

| Study | Frame | Closest inter-leg pair | Gap (mm) |
|---|---:|---|---:|
| Forward | 19 | Hip pitch terminals | 6.14 |
| Reverse | 61 | Ankle terminals | 6.04 |
| Sidestep | 61 | Ankle terminals | 8.96 |
| Turn | 61 | Ankle terminals | 9.15 |

Keep 200 mm for the next harness layout. The measurement is between
bare connector envelopes, not installed wires. The sampled motions
do not bound continuous motion, recovery steps or all joint combinations.
Rev D's hip pitch travel limits still apply.
