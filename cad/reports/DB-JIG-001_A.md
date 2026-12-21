# DB-JIG-001 A — bench caliper targets

Use [Rev B](DB-JIG-001_B.md) for the measured stand. Rev A's 2.5 mm
reliefs are too shallow for the measured 4.42 mm screw tips.

[Print pair (STL, mm)](../print/DB-JIG-001_A.stl) · [Editable source](../source/DB-JIG-001_A.sc) · [STEP](../assemblies/DB-JIG-001_A.step)

![Input cap at left and output plug at right, print orientation](DB-JIG-001_A.png)

These are two independent measuring surfaces for the existing PLA bench.
Do not connect the targets, pull on them or use the calipers as a clamp.
They measure change at the exposed ends of the two axes, including the
effect of shaft tilt. This is not the displacement at the rope plane or
the unbraced [Rev F simulation](knee_baseline.md).

## Check the fit before printing

Measure the actual center screw head OD (`headD`, assumed 5.4) and spindle
opening ID (`boreD`, assumed 20.2) in two directions. The input socket
is Ø5.65 × 3.7 deep. Four Ø5.2 × 2.5 reliefs on Ø10 PCD clear the exposed
reinforcement tips. Check protrusion above the red end face. The output
pilot is Ø19.9 × 8 with a lead-in and Ø21 stop. The dimensions come from
the reference assembly; the printed bench can differ.

Print PLA as supplied, both broad measuring faces on the build plate,
0.16–0.20 mm layers, three walls, no supports. Use elephant-foot
compensation and keep seams off the contact points. Solid PLA equivalents
at 1.24 g/cm³: input 6.31 g, output 5.17 g. Both STEP solids are valid
and the STL has two closed shells. In the reference CAD the cap clears
the brace by 3 mm and the plug clears the four locknuts by at least 1.09 mm.
Changing `headD` and `boreD` to 5.6 and 20.0 and back rebuilt both parts.

## First test: measurement repeatability

1. Disconnect power. Keep the brace fitted and the drum at the same angle.
   Align the four reliefs on the cap with the reinforcement tips. Seat the
   cap on the rotating end face and the plug shoulder on the stationary
   brace. Both rims point toward you. Stop if either part binds or rocks.
2. Remove lateral play with evenly distributed thin tape shims on the
   pilot or inside the cap, or adjust `plugGap` / `socketGap` and reprint.
   The initial nominal radial clearances sum to 0.275 mm. A loose pair
   cannot resolve small movements reliably. Keep seating faces clean.
3. Zero the closed clean calipers. Put the large outside jaws across
   the two Ø20 rims, just inside the outer edges, midway through their
   5 mm width. Align along the center line, use very light contact,
   record the reading and withdraw. Nominal span: 77.125 + 10 + 10 =
   97.125 mm. Check actual span against the caliper range. Use differences,
   not the nominal span, to measure motion.
4. Take five independent readings without removing the targets. Aim for
   max minus min ≤0.02 mm. Gently disturb the targets and check for a
   shifted zero. A 0.01 mm display increment does not guarantee 0.01 mm
   accuracy. If the spread is high, correct the fit or use an indicator.
5. For a later load test, remove the calipers between readings and compare
   unloaded, loaded and unloaded again. Closure = mean unloaded span minus
   loaded span. Reject drift or motion comparable to the no-load scatter.
   Remove both targets before running the motor.

The 11 lb kitchen scale can weigh up to about 4.99 kg including container.
Use it to weigh test masses off the stand. A total 0.50 kg hanging mass
provides 4.90 N along a direct vertical line; this equals a radial closing
force only with the correct line of action and opposing support. A torque
arm, a load applied to the brace and rope loading are different cases.
