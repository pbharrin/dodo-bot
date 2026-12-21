# DB-JIG-001 B — PLA bench radial loading trial

[Three-part STL](../print/DB-JIG-001_B.stl) · [SolidCraft](../source/DB-JIG-001_B.sc) · [STEP](../assemblies/DB-JIG-001_B.step)

![Print layout: input cap, saddle and spindle plug](DB-JIG-001_B.png)

## Fit and printing

| Measured on the bench | Rev B geometry (mm) |
|---|---|
| Spindle opening Ø20.03 | Ø19.83 pilot × 8 long with Ø21 shoulder |
| Center screw head Ø5.28 | Ø5.48 socket |
| Rotating end face Ø18.34 | Ø18 cap body |
| Reinforcement tips 4.42 proud | Four Ø5.2 reliefs 5.20 deep on assumed Ø10 circle |

PLA, print as supplied, 0.16–0.20 mm layers, three walls, no supports.
Keep the seam away from the jaw contacts. At 1.24 g/cm³ solid PLA,
input cap, saddle and plug are 5.99, 21.62 and 5.15 g respectively.
Use actual weighed masses for testing. Three closed STL shells and
three valid STEP solids; the saddle sketch has zero free dimensions.
Changing both fit gaps, tip projection and saddle width and restoring
them rebuilt without interference. Modeled tip clearance is 0.78 mm.
The reference R33 back of the drum contacts both V faces with no solid
overlap; centered, the saddle leaves 3.1 mm each side across the 32.2 mm
drum width. Verify even seating on the print before loading.

## Method

1. Disconnect power. Viewed from the brace, rotate the entire stand 90°
   counterclockwise from motor-left to motor-bottom. Clamp the stand foot
   securely to a rigid vertical support. Keep the brace and ropes installed.
2. Align the cap recesses with the tips and seat the plug fully. Both Ø20
   rims face outward. Remove wobble with thin uniform shims or adjust
   `socketGap` and `plugGap`. The nominal fits allow **0.20 mm combined
   radial play**. Check seating after a gentle disturbance, not just before it.
3. Set the saddle V down on the smooth, convex back of the large drum,
   opposite the motor. Center it across the drum width and above the output
   axis. No weight goes on the brace, plug, input cap, rope or tensioner.
   Mark the drum angle; reject readings if it rolls or the load shifts.
4. Leave the empty saddle in place. With light jaw contact measure the
   outside span of the two rims five times, withdrawing between readings.
   Expect roughly 97.125 mm. Aim for ≤0.02 mm range. Don't leave the
   calipers clamped across the assembly.
5. Weigh a compact, stable packet off the rig. Center it on the 42 × 26 mm
   deck. Start at 100 g (0.981 N), then 250 g (2.45 N) and 500 g (4.90 N)
   only if stable. Use a catch below. The kitchen scale's capacity is not
   a load rating for the fixture. Avoid tall stacks. Use equal dwell times.
6. Record unloaded, loaded and unloaded again for each mass, three cycles.
   The added force in N is `0.00980665 × grams`. Closure is the mean of
   the before and after spans minus the loaded span. Reject zero drift,
   rocking or motion comparable to scatter. If the signal is too small,
   use an indicator rather than escalating load. Remove all pieces before
   running the motor.

This measures relative motion at the exposed ends under **one-sided**
radial loading. The reaction is at the clamped stand, not an equal pull
on the input drum. For FEA correlation reproduce the bench base restraint,
two saddle contacts, bearing load path, existing pretension and target
heights. Do not compare directly with Rev F's bare-chassis closing stiffness.
