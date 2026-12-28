"""Fixed-envelope toe pivot study. Run with the training venv."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import xml.etree.ElementTree as ET

import numpy as np

from gait_v7 import Plates, REPORT, SIDES, strides
from replay_v7 import Drive, SIM, TASKS, bind, load, mj, trial


def vec(values):
    return " ".join(map(str, values))


def transfer(body, old, new, dm, center, length):
    """Add a signed uniform sole strip in ankle coordinates; rebase central inertia."""
    node = body.find("inertial")
    mass = float(node.get("mass"))
    com = np.fromstring(node.get("pos"), sep=" ") + old
    xx, yy, zz, xy, xz, yz = np.fromstring(node.get("fullinertia"), sep=" ")
    inertia = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
    # Central second moment, including the parallel-axis term for the strip.
    q = np.eye(3)*np.trace(inertia)/2-inertia
    q += dm*np.diag([length**2, .08**2, .012**2])/12
    q += mass*dm/(mass+dm)*np.outer(center-com, center-com)
    assert np.linalg.eigvalsh(q).min() > 0
    inertia = np.eye(3)*np.trace(q)-q
    node.attrib.update(mass=str(mass+dm), pos=vec((mass*com+dm*center)/(mass+dm)-new),
                       fullinertia=vec(inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]))


def model(mm, density=.50):
    """Keep the sole from -50 to +110 mm with a 12 mm gap around the pivot."""
    assert 30 <= mm <= 90
    root = ET.parse(SIM/"models/dodo_v7.xml").getroot()
    root.find("compiler").set("meshdir", str(SIM/"models/meshes/v7"))
    h = mm/1000
    for side in SIDES:
        foot = root.find(f".//body[@name='{side}_foot']")
        toe = foot.find("body")
        old, new = np.array([.060, 0, -.064]), np.array([h, 0, -.064])
        toe.set("pos", vec(new))
        delta = h-.060
        center = (old+new)/2 + [0, 0, -.002]
        transfer(foot, np.zeros(3), np.zeros(3), density*delta, center, delta)
        transfer(toe, old, new, -density*delta, center, delta)
        for body, lo, hi, z in [(foot, -.05, h-.006, -.064), (toe, .006, .110-h, 0)]:
            geom = body.find("geom[@name]")
            geom.attrib.update(pos=vec([(lo+hi)/2, 0, z]), size=vec([(hi-lo)/2, .04, .006]))
            body.find("site").set("pos", vec([(lo+hi)/2, 0, z-.006]))
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def init():
    global actor, ref
    actor = load(SIM/"policies/v7_warp_150m")
    ref = Drive()


def locked_inertia(robot):
    m = robot.model
    matrix = np.empty((m.nv, m.nv))
    mj.mj_fullM(m, robot.data, matrix)
    indices = np.r_[0:6, robot.dofs]
    return matrix[np.ix_(indices, indices)]


def evaluate(job):
    mm, density, task, speed, seconds, seeds, pushes = job
    robot = Drive(model=model(mm, density))
    m = robot.model
    np.testing.assert_allclose(robot.data.subtree_com[1], ref.data.subtree_com[1], atol=1e-8)
    np.testing.assert_allclose(m.body_mass.sum(), ref.model.body_mass.sum(), atol=1e-10)
    np.testing.assert_allclose(locked_inertia(robot), locked_inertia(ref), atol=1e-8)
    for side in SIDES:
        foot, toe = [m.geom(side+"_"+p) for p in ("foot", "toe")]
        edges = [g.pos[0]+dx+sign*g.size[0] for g, dx in [(foot, 0), (toe, mm/1000)]
                 for sign in (-1, 1)]
        np.testing.assert_allclose(np.array(edges)*1000, [-50, mm-6, mm+6, 110])
    bind(actor, robot)
    actor.cfg.episode_length = round(seconds/actor.env.dt)
    if task in ("slow", "forward"):
        TASKS[task] = [speed, 0, 0]
    rows = []
    for seed in seeds:
        ep = actor.new_episode(seed)
        ep["stepping"] = float(task != "stand")
        if not pushes:
            ep["pushes"][:] = 0
        obs = Plates(robot, seconds)
        r, _ = trial(actor, robot, ep, task, observe=obs)
        x = obs.data[:obs.t]
        row = dict(mm=mm, density=density, task=task, cmd=TASKS[task], seed=seed, pushes=pushes,
                   failure=r["failure"], seconds=r["seconds"], overspeed=r["overspeed"],
                   flex=x[:, :, 5].max(), contacts=r["interleg_proxy_ticks"], sat=r["saturation_pct"])
        if not r["failure"] and not r["overspeed"]:
            x = x[round(2/robot.dt):]
            fz = x[:, :, 0].sum(axis=1)
            assert abs(fz.mean()/(-m.opt.gravity[2]*m.body_mass.sum())-1) < .02
            row.update(velocity=r["velocity"], watts=r["energy"]["average_W"],
                       clearance=np.mean(r["peak_clearance_mm"]),
                       drum_share=x[:, :, -1].sum()/fz.sum())
            if task == "forward":
                late = [st[int(.75*len(st)):] for leg in x.transpose(1, 0, 2)
                        for st, sw in strides(leg, robot.dt)]
                row.update(strides=len(late), impulse=np.mean([v[:, 1].sum()*robot.dt for v in late]),
                           cop=np.mean([np.average(v[:, 4], weights=v[:, 0]) for v in late]),
                           ankle=np.mean([np.sqrt(np.mean(v[:, 13]**2)) for v in late]),
                           knee=np.mean([np.sqrt(np.mean(v[:, 12]**2)) for v in late]))
        rows.append(row)
    return rows


def summary(rows):
    for mm in sorted({r["mm"] for r in rows}):
        group = [r for r in rows if r["mm"] == mm]
        ok = [r for r in group if "watts" in r and r["task"] == "forward"]
        print(mm, "ok", len(group)-sum("watts" not in r for r in group), "/", len(group),
              "limit", sum(r["flex"] >= 35 for r in group), "peak", round(max(r["flex"] for r in group), 2),
              "contacts", sum(bool(r["contacts"]) for r in group), end=" ")
        if ok:
            vx = np.mean([r["velocity"][0] for r in ok])
            print(round(vx, 4), round(np.mean([r["watts"] for r in ok])/(3.6*vx), 3),
                  *(round(np.mean([r[k] for r in ok]), 4) for k in
                    ("watts", "impulse", "cop", "ankle", "knee", "clearance", "drum_share")))
        else:
            print()


def plot():
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout="constrained")
    for name, label, color in (("grid", "0.30 m/s command", "#006e72"),
                               ("matched", "≈0.279 m/s achieved", "#b55829")):
        rows = json.loads((REPORT/f"v7_hinge_{name}.json").read_text())
        pos = sorted({r["mm"] for r in rows if r["mm"] >= 40})
        data = []
        for mm in pos:
            g = [r for r in rows if r["mm"] == mm]
            vx = np.mean([r["velocity"][0] for r in g])
            data.append([vx, np.mean([r["watts"] for r in g])/(3.6*vx),
                         np.mean([r["impulse"] for r in g]), np.mean([r["ankle"] for r in g])])
        for ax, y in zip(axes.flat, np.array(data).T):
            ax.plot(pos, y, "o-" if name == "grid" else "s--", color=color, label=label, ms=5)
    for ax, title in zip(axes.flat, ("Forward speed · m/s", "Estimated battery energy · Wh/km",
                                     "Late stance: fore-aft impulse · N s", "Late stance: ankle RMS torque · N m")):
        ax.set(title=title, xticks=range(40, 91, 5))
        ax.axvline(60, color="#798591", lw=1, linestyle=":")
        ax.grid(axis="y", alpha=.2)
        ax.spines[["top", "right"]].set_visible(False)
    axes[1, 0].axhline(0, color="#798591", lw=1)
    axes[0, 1].legend(frameon=False)
    fig.suptitle("Dodo v7   |   Toe hinge position, eight paired trials per point", fontsize=15)
    fig.supxlabel("Distance ahead of ankle (mm)  ·  dotted line: current hinge  ·  30 and 35 mm excluded due to falls", fontsize=10)
    fig.savefig(REPORT/"v7_hinge.png", dpi=160)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=5)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--validate", type=int, nargs="+")
    mode.add_argument("--matched", action="store_true")
    mode.add_argument("--holdout", action="store_true")
    mode.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    if args.plot:
        plot()
        raise SystemExit
    jobs = []
    if args.holdout:
        name = "holdout"
        jobs = [(mm, .5, "forward", .30, 20, range(start, start+4), True)
                for mm in (58, 60, 65) for start in range(40, 64, 4)]
    elif args.matched:
        name = "matched"
        # Offset each speed command by the observed grid speed gap to 65 mm.
        jobs = [(mm, .5, "forward", .30-gap, 20, range(8), False)
                for mm, gap in [(45, .018), (50, .0135), (55, .009), (60, .0045), (65, 0)]]
    elif args.validate:
        name = "validation"
        for mm in args.validate:
            for task in ("forward", "reverse", "side", "slow", "turn", "stand"):
                jobs.append((mm, .5, task, .1 if task == "slow" else .3, 20 if task == "forward" else 15,
                             range(20, 28) if task == "forward" else range(28, 32), True))
    else:
        name = "grid"
        jobs = [(mm, .5, "forward", .3, 20, range(8), False) for mm in range(30, 91, 5)]
    with ProcessPoolExecutor(args.workers, initializer=init) as pool:
        rows = [r for batch in pool.map(evaluate, jobs) for r in batch]
    (REPORT/f"v7_hinge_{name}.json").write_text(json.dumps(rows, indent=2, allow_nan=False)+"\n")
    summary(rows)
