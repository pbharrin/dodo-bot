# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["mujoco==3.17.0", "numpy"]
# ///
"""Reproducible isolated drive checks: uv run simulation/models/check_v7_drive.py"""
import numpy as np

from v7_drive import Drive


def check():
    drive = Drive()
    m, d = drive.model, drive.data
    p = drive.params
    assert m.nu == 10 and len(set(drive.dofs)) == 10
    np.testing.assert_allclose(m.dof_armature[drive.dofs], p["armature_kg_m2"])
    toes = [m.joint(s+"_toe_pitch").id for s in ("left", "right")]
    assert not m.dof_armature[m.jnt_dofadr[toes]].any()
    assert not set(toes).intersection(m.actuator_trnid[:, 0])
    print("Reflected inertia kg m²:", p["armature_kg_m2"])

    # Free of gravity and floor contact; start both toes flexed.
    m.opt.gravity[:] = 0
    d.qpos[2] += 1
    qtoe = m.jnt_qposadr[toes]
    d.qpos[qtoe] = np.radians(-25)
    history = []
    for _ in range(round(.5/drive.dt)):
        drive.step(np.zeros(10))
        history.append(np.degrees(d.qpos[qtoe]))
    assert np.max(history) < .1 and np.max(np.abs(history[-1])) < .1
    print("Toe angles after 0.5 s (deg):", history[-1])

    # Drive every channel from rest; confirm no toe index shifts right-leg commands.
    for direction in (1, -1):
        drive.reset()
        sample = drive.step(np.full(m.nu, direction*.4))
        np.testing.assert_allclose(sample.torque, direction*10.)
        np.testing.assert_allclose(sample.current, direction*15.1723, atol=.0001)
        np.testing.assert_allclose(d.qfrc_actuator[drive.dofs], sample.torque)

    # Exercise the actual servo across the voltage knee, overspeed and braking.
    i = m.actuator("right_knee_pitch").id
    for sign in (1, -1):
        for speed, expected in [(20, 10), (23, 7.6423), (24, 3.3834), (25, 0), (-24, 10)]:
            drive.reset()
            d.qpos[drive.qpos[i]] = -.7*sign
            d.qvel[drive.dofs[i]] = speed*sign
            target = np.zeros(10)
            target[i] = sign
            sample = drive.step(target)
            np.testing.assert_allclose(sample.torque[i], expected*sign, atol=.0001)
            assert sample.overspeed[i] == (speed == 25)
            motor_power = sample.current[i]*drive.gain*sample.velocity[i]
            joint_power = sample.torque[i]*sample.velocity[i]
            assert motor_power >= joint_power - 1e-8
            assert abs(sample.current[i]) <= p["current_A"]
    print("Torque-speed and braking checks passed, no-load rad/s:", drive.no_load)

    for delay in (0, 10, 20, 40):
        trial = Drive(latency_ms=delay, current_A=5)
        for tick in range(round(delay*.001/trial.dt)+1):
            sample = trial.step(np.full(10, .4))
            if tick < round(delay*.001/trial.dt):
                assert not trial.data.ctrl.any()
        np.testing.assert_allclose(trial.data.ctrl, .4)
        np.testing.assert_allclose(sample.current, 5)
        trial.reset()
        assert not trial.data.ctrl.any()
    print("5 A clipping and 0/10/20/40 ms command delay passed")

    for cap in (6, 8, 10, 12, 15):
        trial = Drive(torque_Nm=cap)
        sample = trial.step(np.full(10, .8))
        expected = min(cap, 22*drive.gain*.85)
        np.testing.assert_allclose(sample.torque[3], expected)
        print(f"{cap:2} Nm requested cap: {sample.torque[3]:.3f} Nm, {sample.current[3]:.3f} A")


if __name__ == "__main__":
    check()
