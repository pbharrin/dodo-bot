"""Rigid-capstan drive for local v7 MuJoCo replay (SI units, peak q-axis amps)."""
from collections import deque
from dataclasses import dataclass
import json
from pathlib import Path

import mujoco as mj
import numpy as np


def torque_bounds(speed, params, xp=np):
    """Signed electrical limits for NumPy replay and JAX/MJX training."""
    gain = params["ratio"] * params["kt_Nm_per_A"]
    speed = xp.asarray(speed)[..., None]
    sign = xp.array([-1., 1.])
    voltage = params["bus_V"] / np.sqrt(3) - sign * speed * (gain / 1.5)
    amps = xp.clip(voltage / params["phase_ohm"], 0, params["current_A"])
    eta = params["efficiency"]
    return sign * amps * gain * xp.where(speed * sign < 0, 1/eta, eta)


@dataclass(frozen=True)
class Sample:
    velocity: np.ndarray
    torque: np.ndarray
    current: np.ndarray
    limits: np.ndarray
    overspeed: np.ndarray


class Drive:
    """Owns a model and data pair. Call step(target) once per physics tick.

    Targets and samples use actuator order, not the 12-hinge qpos order.
    The position servo stays in MuJoCo; its force bounds change each tick.
    """
    def __init__(self, folder=Path(__file__).parent, *, latency_ms=0, model=None, **overrides):
        folder = Path(folder)
        p = json.loads((folder / "dodo_v7_manifest.json").read_text())["drive"]
        allowed = {"bus_V", "current_A", "efficiency", "torque_Nm", "phase_ohm",
                   "rotor_kg_m2", "damping", "friction", "toe_stiffness", "toe_damping"}
        if overrides.keys() - allowed:
            raise ValueError(f"Unknown parameters: {overrides.keys() - allowed}")
        p.update(overrides)
        for key in allowed:
            if not np.isfinite(p[key]) or p[key] < 0 or (p[key] == 0 and key not in
                    {"damping", "friction", "toe_stiffness", "toe_damping"}):
                raise ValueError(key)
        if p["efficiency"] > 1:
            raise ValueError("efficiency must be <= 1")
        self.model = m = model if model is not None else mj.MjModel.from_xml_path(str(folder / "dodo_v7.xml"))
        self.data = mj.MjData(m)
        self.dt = m.opt.timestep
        ticks = latency_ms / (1000*self.dt)
        if ticks < 0 or not np.isclose(ticks, round(ticks)):
            raise ValueError("latency must be a nonnegative multiple of the timestep")
        self.delay = round(ticks)
        joints = m.actuator_trnid[:, 0]
        self.qpos = m.jnt_qposadr[joints]
        self.dofs = m.jnt_dofadr[joints]
        p["armature_kg_m2"] = (p["rotor_kg_m2"] + p["input_kg_m2"]) * p["ratio"]**2
        m.dof_armature[self.dofs] = p["armature_kg_m2"]
        m.dof_damping[self.dofs] = p["damping"]
        m.dof_frictionloss[self.dofs] = p["friction"]
        if m.nv != 6 + m.nu:  # Rigid-foot comparisons weld both toe bodies.
            for side in ("left", "right"):
                toe = m.joint(side+"_toe_pitch").id
                m.jnt_stiffness[toe] = p["toe_stiffness"]
                m.dof_damping[m.jnt_dofadr[toe]] = p["toe_damping"]
        self.params = p
        self.gain = p["ratio"] * p["kt_Nm_per_A"]
        # Peak phase voltage under ideal space-vector modulation. With peak
        # Iq, electrical air-gap power = 1.5 * back_emf * Iq = tau * omega.
        self.voltage = p["bus_V"] / np.sqrt(3)
        self.no_load = 1.5 * self.voltage / self.gain
        mj.mj_setConst(m, self.data)
        self.reset()

    def reset(self):
        mj.mj_resetDataKeyframe(self.model, self.data, 0)
        self.pending = deque(self.data.ctrl.copy() for _ in range(self.delay))
        self.model.actuator_forcerange[:] = self.bounds(np.zeros(self.model.nu))
        mj.mj_forward(self.model, self.data)

    def torque_per_amp(self, speed, sign):
        eta = self.params["efficiency"]
        # At rest use the conservative motoring convention for holding torque.
        return self.gain * np.where(speed * sign < 0, 1/eta, eta)

    def bounds(self, speed):
        """Signed output bounds; beyond no-load allow braking, never force regen."""
        cap = self.params["torque_Nm"]
        return np.clip(torque_bounds(speed, self.params), -cap, cap)

    def step(self, target):
        target = np.asarray(target, dtype=float)
        if target.shape != (self.model.nu,) or not np.isfinite(target).all():
            raise ValueError("Expected ten finite position targets in radians")
        self.pending.append(target.copy())
        self.data.ctrl[:] = self.pending.popleft()
        velocity = self.data.qvel[self.dofs]
        limits = self.bounds(velocity)
        self.model.actuator_forcerange[:] = limits
        mj.mj_step(self.model, self.data)
        torque = self.data.actuator_force.copy()
        return Sample(velocity, torque, torque / self.torque_per_amp(velocity, torque),
                      limits, np.abs(velocity) > self.no_load)
