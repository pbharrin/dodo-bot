"""Paired flat-ground replay of the same v7 controller with free and fixed toes."""
import argparse
import json
import xml.etree.ElementTree as ET

import numpy as np

from replay_v7 import Drive, SIM, TASKS, bind, load, mj, trial


def rigid_foot():
    robot = Drive()
    original = robot.model
    folder = SIM / "models"
    root = ET.parse(folder / "dodo_v7.xml").getroot()
    root.find("compiler").set("meshdir", str(folder / "meshes/v7"))
    # Keep both toe bodies, inertias and contact boxes. No penalty springs.
    for side in ("left", "right"):
        toe = root.find(f".//body[@name='{side}_toe']")
        toe.remove(toe.find("joint"))
    root.find("keyframe/key").set("qpos", " ".join(map(str, np.delete(original.key("home").qpos, [12, 18]))))
    robot.model = m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    robot.data = mj.MjData(m)
    joint = m.actuator_trnid[:, 0]
    robot.qpos, robot.dofs = m.jnt_qposadr[joint], m.jnt_dofadr[joint]
    robot.reset()
    assert m.nv == 16 and m.nu == 10
    np.testing.assert_allclose(m.body_mass, original.body_mass)
    np.testing.assert_allclose(m.body_inertia, original.body_inertia)
    np.testing.assert_allclose(m.geom_size, original.geom_size)
    np.testing.assert_allclose(m.dof_armature[robot.dofs], original.dof_armature[original.jnt_dofadr[original.actuator_trnid[:, 0]]])
    return robot


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--pushes", action="store_true")
    ap.add_argument("--seeds", type=int, default=8)
    args = ap.parse_args()
    actor = load(SIM / "policies/v7_warp_150m")
    actor.cfg.episode_length = round(20 / actor.env.dt)
    robots = {"pliant": Drive(), "rigid": rigid_foot()}
    np.testing.assert_allclose(robots["pliant"].data.geom_xpos, robots["rigid"].data.geom_xpos)
    rows = []
    for seed in range(args.seeds):
        ep = actor.new_episode(seed)
        ep["stepping"] = 1.
        if not args.pushes:
            ep["pushes"][:] = 0
        for name, robot in robots.items():
            bind(actor, robot)
            row, frames = trial(actor, robot, ep, "forward", capture=name == "pliant")
            if frames:
                row["peak_flex_deg"] = np.rad2deg(-np.min(np.array(frames)[:, [12, 18]], axis=0)).tolist()
            rows.append(dict(seed=seed, foot=name, **row))
    out = SIM / "reports" / ("v7_toes_pushes.json" if args.pushes else "v7_toes_flat.json")
    out.write_text(json.dumps(dict(command=TASKS["forward"], pushes=args.pushes, episodes=rows),
                              indent=2, allow_nan=False) + "\n")
    for name in robots:
        ok = [r for r in rows if r["foot"] == name and not r["failure"]]
        print(name, len(ok), "/", args.seeds)
        if ok:
            print("velocity", np.mean([r["velocity"] for r in ok], axis=0),
                  "peak clearance mm", np.mean([r["peak_clearance_mm"] for r in ok]),
                  "power W", np.mean([r["energy"]["average_W"] for r in ok if "energy" in r]))
