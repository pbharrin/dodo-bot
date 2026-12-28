# Dodo v7 — Phase 2 actuator model

Run `uv run simulation/models/check_v7_drive.py` from the repository root.
The [builder](../models/build_model_v7.py) generates the baseline XML and
the `drive` block of the [manifest](../models/dodo_v7_manifest.json).
The XML alone supports a static ±10 N·m servo limit. Use
[`Drive`](../models/v7_drive.py) for speed-dependent limits, current and
delay. Each instance owns its MuJoCo model because force limits are mutable.
The existing v6 training and policy replay paths do not use this wrapper.

```python
from simulation.models.v7_drive import Drive

robot = Drive(latency_ms=20, bus_V=22.2, torque_Nm=10)
target = robot.data.qpos[robot.qpos].copy()  # radians, 10 powered joints
for _ in range(round(.020 / robot.dt)):      # one 50 Hz command interval
    sample = robot.step(target)
    print(sample.torque, sample.velocity, sample.current)
```

`step` samples joint velocity before the physics tick, reports applied
servo torque for that tick, and advances by 2 ms. Neither toe occupies a
control channel. Call `reset()` between episodes to clear delayed commands.
Sample arrays follow actuator order. `current` is signed peak q-axis A,
not DC bus A. `limits` holds negative and positive bounds in N·m.

## Mechanical assumptions

- At 8.4375:1, reflect the bare rotor (0.000260 kg·m²) and input drum
  with four reinforcement and four rotor screws (0.000001888 kg·m² for
  the target profile) by the square of the ratio. Total armature is
  0.0186442 kg·m² per powered hinge. The builder integrates around the
  input bearing axis using the common yaw hardware, then applies it to all
  ten drives. The 24.125 g spinning assembly uses the scaled slice mass,
  not the 25 g bench alternative. No mass is added to the rigid bodies.
- Position gains 30 N·m/rad and 1 N·m·s/rad; additional viscous damping
  0.05 N·m·s/rad and dry friction 0.05 N·m. Passive toes use 0.35 N·m/rad,
  0.025 N·m·s/rad and no reflected inertia. These are tuning assumptions.
  MuJoCo uses implicitfast at 500 Hz. Tendon stretch and slip are absent.

## Electrical envelope

Use peak phase quantities with zero d-axis current, ideal space-vector
modulation and negligible inductance. For ratio N, joint speed w and
Kt = 0.0919 N·m/A, back EMF is `E = (2/3) Kt N w`. The factor follows
from `1.5 E Iq = motor torque × motor speed`. For each torque direction
`s = ±1`, available current magnitude is
`clip((Vbus/√3 − s E) / Rphase, 0, Imax)`. Rphase = 0.080 Ω is provisional:
one pair on a damaged motor. Imax = 22 A is a scenario ceiling based on
reported motor data, not a qualified XDrive or thermal limit.

Multiply current by `Kt N η` for motoring/holding or `Kt N / η` for
backdriving, then apply the mechanical cap. Infer current from delivered
servo torque using the same convention. This lumped efficiency (η = 0.85)
approximates losses even during rotor acceleration; it does not resolve
shaft and rope torques separately. Braking assumes an available energy
sink. Beyond no-load speed `overspeed` flags the sample, motoring torque
is zero and braking remains available; forced regeneration, bus rise and
field weakening are not modeled. Do not use this region for battery sizing.

## Isolated checks — MuJoCo 3.17.0

| Requested cap, N·m | Delivered at rest, N·m | Estimated Iq, A |
|---:|---:|---:|
| 6 | 6 | 9.10 |
| 8 | 8 | 12.14 |
| 10 | 10 | 15.17 |
| 12 | 12 | 18.21 |
| 15 | 14.50 | 22.00 |

At 22.2 V, the 10 N·m limit holds to 22.45 rad/s. Tested both directions:
7.64 N·m at 23 rad/s, 3.38 at 24, zero motoring at 25; ideal no-load
speed 24.79 rad/s. Braking at 24 rad/s reached the 10 N·m cap. At
19.8 V, the calculated full-torque threshold is 19.77 rad/s.

All ten channels passed signed torque checks. A 5 A override clipped
current at 0, 10, 20 and 40 ms command delays. In an unloaded zero-gravity
test both passive toes returned from −25° to −0.018° after 0.5 s.
These are isolated simulation checks, not walking or bench results.
