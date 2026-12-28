"""CPU transfer check: .venv/bin/python simulation/analysis/replay_v7.py"""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM/"training"), str(SIM/"models")]
import replay_mujoco as replay
from v7_drive import Drive
from actuator_power import summarize

mj = replay.mujoco
TASKS = dict(stand=[0, 0, 0], march=[0, 0, 0], forward=[.3, 0, 0],
             reverse=[-.1, 0, 0], side=[0, .1, 0], turn=[0, 0, .5])


def load(path):
    cfg = replay.evaluate.saved_env_config(json.loads((path / "config.json").read_text())["env"])
    env = replay.dodo_env.DodoStepInPlace(config=cfg, config_overrides={"impl": "jax"})
    policy, _ = replay.evaluate.load_policy(path, env)
    return replay.Replay(env, policy)


def bind(actor, robot):
    m = robot.model
    for i in range(m.nu):
        assert m.actuator(i).name == actor.base_model.actuator(i).name == m.joint(m.actuator_trnid[i, 0]).name
    actor.qpos_index, actor.qvel_index = robot.qpos, robot.dofs
    actor.imu = m.site("imu").id
    actor.gyro_adr = m.sensor("gyro").adr[0]
    np.testing.assert_allclose(m.key("home").qpos[robot.qpos], actor.default_pose)


def trial(actor, robot, ep, task, capture=False, observe=None):
    robot.reset()
    m, d = robot.model, robot.data
    dt = actor.env.dt
    sub = round(dt/robot.dt)
    assert np.isclose(sub*robot.dt, dt)
    yaw = ep["yaw"]
    d.qpos[3:7] = [np.cos(yaw/2), 0, 0, np.sin(yaw/2)]
    d.qpos[robot.qpos] += ep["joint_noise"]
    d.qpos[2] += .01
    d.qvel[:6] = ep["base_vel"]
    d.ctrl[:] = d.qpos[robot.qpos]
    for initial in robot.pending:
        initial[:] = d.ctrl
    mj.mj_forward(m, d)
    rng = np.random.default_rng(ep["noise_seed"])
    state = dict(ep, phase=np.mod([ep["phase0"], ep["phase0"]+.5], 1.),
                 command=np.array(TASKS[task]), last_act=np.zeros(10))
    filt = np.zeros(10)
    samples, contacts, positions, frames, clearance = [], [], [], [], []
    sole = [m.geom(f"{side}_{part}").id for side in ("left", "right") for part in ("foot", "toe")]
    interleg_ticks = 0
    floor = [[m.sensor(f"{side}_{part}_floor_found").adr[0] for part in ("foot", "toe")]
             for side in ("left", "right")]
    duration = len(ep["pushes"])*dt
    reason = None
    for tick, push in enumerate(ep["pushes"]):
        action = actor.act(actor.obs(d, state, rng))
        d.qvel[:2] += push
        filt += actor.env._filter_alpha*(action-filt)
        target = actor.default_pose + actor.cfg.action_scale*filt
        for _ in range(sub):
            samples.append(robot.step(target))
            if observe is not None:
                observe(samples[-1])
            interleg_ticks += int(any(0 not in c.geom for c in d.contact))
        state["phase"] = (state["phase"]+ep["gait_freq"]*dt) % 1.
        state["last_act"] = action
        contacts.append((d.sensordata[floor] > 0).any(axis=1))
        # Lowest point across both oriented sole boxes, rather than heel-center height.
        bottom = d.geom_xpos[sole, 2] - (abs(d.geom_xmat[sole, 6:])*m.geom_size[sole]).sum(axis=1)
        clearance.append(bottom.reshape(2, 2).min(axis=1))
        positions.append(d.qpos[:7].copy())
        if capture and tick % 2 == 0:
            frames.append(d.qpos.copy())
        if not np.isfinite(d.qpos).all() or d.warning.number.any():
            raise RuntimeError(f"Invalid physics at {d.time}")
        if d.site_xmat[actor.imu, 8] < .7 or d.qpos[2] < .25:
            reason = "tilt" if d.site_xmat[actor.imu, 8] < .7 else "height"
            break
    tau = np.abs([s.torque for s in samples])
    row = dict(seconds=round(d.time, 4), failure=reason, peak_Nm=float(tau.max()),
               interleg_proxy_ticks=interleg_ticks,
               saturation_pct=float(100*np.mean(tau >= robot.params["torque_Nm"]-.001)),
               overspeed=any(bool(s.overspeed.any()) for s in samples))
    if not reason:
        assert abs(d.time-duration) < 1e-6
        start = round(2/dt)
        pos = np.asarray(positions)[start-1:]
        # Ground-plane displacement in the instantaneous heading frame.
        w, x, y, z = pos[:, 3:7].T
        heading = np.unwrap(np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
        dx, dy = np.diff(pos[:, :2], axis=0).T
        c, s = np.cos(heading[:-1]), np.sin(heading[:-1])
        speed = np.array([sum(c*dx+s*dy), sum(-s*dx+c*dy), heading[-1]-heading[0]])/(duration-2)
        contact = np.array(contacts)[start:]
        heights = np.asarray(clearance)[start:] * 1000
        row.update(velocity=speed.tolist(), swing_fraction=(~contact).mean(axis=0).tolist(),
                   peak_clearance_mm=heights.max(axis=0).tolist(),
                   fraction_above_5mm=(heights > 5).mean(axis=0).tolist(),
                   liftoffs=(contact[:-1] & ~contact[1:]).sum(axis=0).tolist())
        if not row["overspeed"]:
            row["energy"] = summarize(robot, samples[start*sub:])
    return row, frames


def main(args):
    TASKS["forward"][0] = args.forward
    actor = load(args.policy)
    actor.cfg.episode_length = round(args.seconds/actor.env.dt)
    episodes = {}
    for task in args.tasks:
        for seed in range(args.seeds):
            ep = actor.new_episode(seed)
            ep["stepping"] = float(task != "stand")
            ep["commands"] = [np.array(TASKS[task])] * len(ep["commands"])
            if not args.pushes:
                ep["pushes"][:] = 0
            episodes[task, seed] = ep
    rows = []
    if not args.skip_v6 and actor.cfg.model == "v6":
        for (task, seed), ep in episodes.items():
            rec, _ = actor.run(ep, replay.CONDITIONS["full_solver_dt2ms"])
            rows.append(dict(model="v6", task=task, seed=seed, seconds=len(rec["alive"])*actor.env.dt,
                             failure=None if rec["alive"][-1] else "fall"))
        print("v6 completed", sum(not r["failure"] for r in rows), "/", len(rows), flush=True)
    robot = Drive(args.model_dir, latency_ms=args.latency, torque_Nm=args.torque)
    bind(actor, robot)
    for (task, seed), ep in episodes.items():
        row, frames = trial(actor, robot, ep, task, args.gif and task == "forward" and seed == args.gif_seed)
        rows.append(dict(model="v7", task=task, seed=seed, **row))
        print(task, seed, row["seconds"], row["failure"], np.round(row.get("velocity", []), 3),
              round(row.get("energy", {}).get("average_W", 0), 2) if "energy" in row else "-", flush=True)
        if frames:
            render(robot.model, frames, args.gif)
    report = dict(policy=args.policy.name, seconds=args.seconds, pushes=args.pushes,
                  v7_mass_kg=float(robot.model.body_mass.sum()), latency_ms=args.latency,
                  v7_drive=robot.params, commands=TASKS, episodes=rows)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


def render(model, frames, path):
    from PIL import Image
    d = mj.MjData(model)
    camera = mj.MjvCamera()
    camera.azimuth, camera.elevation, camera.distance = 110, -12, 1.25
    images = []
    with mj.Renderer(model, 360, 480) as renderer:
        for q in frames[:150]:
            d.qpos[:] = q
            mj.mj_forward(model, d)
            camera.lookat[:] = [*q[:2], .31]
            renderer.update_scene(d, camera=camera)
            images.append(Image.fromarray(renderer.render()).convert("P", palette=Image.Palette.ADAPTIVE))
    path.parent.mkdir(parents=True, exist_ok=True)
    images[0].save(path, save_all=True, append_images=images[1:], duration=40, loop=0)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--policy", type=Path, default=SIM/"policies/stage2_com",
                   help="Run directory containing config.json and params.pkl")
    p.add_argument("--seeds", type=int, default=3)
    p.add_argument("--seconds", type=int, default=10)
    p.add_argument("--tasks", nargs="+", choices=TASKS, default=list(TASKS))
    p.add_argument("--skip-v6", action="store_true")
    p.add_argument("--pushes", action="store_true")
    p.add_argument("--torque", type=float, default=10)
    p.add_argument("--forward", type=float, default=.3, help="Forward speed command (m/s)")
    p.add_argument("--latency", type=int, default=0)
    p.add_argument("--model-dir", type=Path, default=SIM/"models")
    p.add_argument("--out", type=Path)
    p.add_argument("--gif", type=Path)
    p.add_argument("--gif-seed", type=int, default=0)
    opts = p.parse_args()
    if opts.out is None:
        opts.out = (SIM/"reports/v7_replay.json" if opts.policy == SIM/"policies/stage2_com"
                    else opts.policy/"v7_replay.json")
    if opts.seeds < 1 or opts.seconds <= 2:
        p.error("Require positive seeds and >2 s per trial")
    main(opts)
