"""Generate SolidCraft motion studies from v6 replay, without training.

Run from the repository root with the simulation training environment:
.venv/bin/python cad/source/leg_motion.py OUTPUT_DIRECTORY
Append --bilateral to update the full robot's existing studies with both legs.
"""
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "simulation/training"))
import replay_mujoco as replay
import numpy as np


JOINTS = ["Hip yaw", "Hip roll", "Hip pitch", "Knee pitch", "Ankle pitch"]


class Capture(replay.Replay):
    def obs(self, d, ep, noise_rng):
        self.poses.append(d.qpos[self.indices].copy())
        return super().obs(d, ep, noise_rng)


def study(name, angles, bilateral=False):
    keys = []
    for side, block in enumerate(np.split(angles, 2 if bilateral else 1, axis=1)):
        prefix = "Right " if side else ""
        keys.extend(dict(joint=prefix+joint, points=[[i, round(float(q), 6)] for i, q in enumerate(column)])
                    for joint, column in zip(JOINTS, block.T, strict=True))
        keys.append(dict(joint=prefix+"Toe pitch", points=[[0, 0], [len(angles)-1, 0]]))
    params = dict(name=name, steps=len(angles)-1, keys=keys)
    if bilateral:
        params["study"] = name
    return dict(command="motion.study", params=params)


def main(folder, bilateral=False):
    run = ROOT / "simulation/policies/stage2_com"
    cfg = replay.evaluate.saved_env_config(json.loads((run / "config.json").read_text())["env"])
    env = replay.dodo_env.DodoStepInPlace(config=cfg, config_overrides={"impl": "jax"})
    policy, _ = replay.evaluate.load_policy(run, env)
    robot = Capture(env, policy)
    sides = ["left_", "right_"] if bilateral else ["left_"]
    robot.indices = [int(robot.base_model.joint(side + j.lower().replace(" ", "_")).qposadr[0])
                     for side in sides for j in JOINTS]
    print(env.xml_path, env.dt, robot.indices)
    assert np.isclose(env.dt, .02)
    cases = {"Forward": [.3, 0, 0], "Reverse": [-.1, 0, 0],
             "Sidestep": [0, .1, 0], "Turn": [0, 0, .5]}
    studies = []
    for name, velocity in cases.items():
        ep = robot.new_episode(0)
        ep["stepping"] = 1.
        ep["pushes"][:] = 0
        ep["commands"] = [np.array(velocity)] * len(ep["commands"])
        robot.poses = []
        rec, _ = robot.run(ep, replay.CONDITIONS["full_solver_dt2ms"])
        if len(robot.poses) < 201 or not rec["alive"][:200].all():
            raise ValueError(f"{name} replay did not reach 4 s")
        # qpos is relative to the built-in rest rotations. Keep time alignment.
        q = np.rad2deg(np.array(robot.poses)[100:201])
        print(name, q.min(axis=0).round(2), q.max(axis=0).round(2))
        studies.append(study(name, q, bilateral))
    if bilateral:
        studies.append(study("Rest", np.zeros((2, 10)), True))
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "walking.json").write_text(json.dumps(studies))


if __name__ == "__main__":
    main(Path(sys.argv[1]), "--bilateral" in sys.argv[2:])
