"""Virtual rocker soles, ankle-centred roll-over paths and paired v7 replay."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.optimize import least_squares

from gait_v7 import Plates, REPORT, SIDES, strides
from hinge_v7 import locked_inertia, vec
from replay_v7 import Drive, SIM, TASKS, bind, load, mj, trial


RADII = (75, 100, 125, 150, 200, 300, 500)
FLAT = (0, 0, 0, 0)
TIP = (0, 0, 125, 30)
DUAL = (200, 15, 100, 40)
RIGID_TIP = (0, 0, 100, 40)
FINALISTS = [(FLAT, False), (TIP, False), (DUAL, False), (FLAT, True), (DUAL, True)]


def profile(lo, hi, radius, run, heel, n):
    """Sagittal vertices in mm from the ankle. Negative run means a full rocker."""
    if run < 0:
        x = np.linspace(lo, hi, n+1)
        u = x-30
    elif radius:
        u = np.linspace(0, run, n+1)
        x = lo+run-u if heel else hi-run+u
        x = np.r_[x, hi if heel else lo]
        u = np.r_[u, 0]
    else:
        x, u = np.array([lo, hi]), np.zeros(2)
    z = radius-np.sqrt(radius**2-u**2)
    assert max(z) <= 10 and np.isfinite(z).all()
    return np.array([(a, y, b) for a, b in [*zip(x, z), (lo, 12), (hi, 12)]
                     for y in (-40, 40)])


def build(shape, rigid, n):
    rh, lh, rt, lt = shape
    root = ET.parse(SIM/"models/dodo_v7.xml").getroot()
    root.find("compiler").set("meshdir", str(SIM/"models/meshes/v7"))
    parts = {}
    for name, lo, hi, r, length, origin in (
            ("foot", -50, 54, rh, lh, [0, 0, 70]),
            ("toe", 66, 110, rt, lt, [60, 0, 6])):
        verts = (profile(lo, hi, r, length, name == "foot", n)-origin)/1000
        parts[name] = verts
        if n:
            ET.SubElement(root.find("asset"), "mesh", name=name+"_sole", vertex=vec(verts.ravel()))
        for s in SIDES:
            body = root.find(f".//body[@name='{s}_{name}']")
            if rigid and name == "toe":
                body.remove(body.find("joint"))
            if n:
                g = body.find("geom[@name]")
                del g.attrib["pos"], g.attrib["size"]
                g.attrib.update(type="mesh", mesh=name+"_sole")
    if rigid:
        key = root.find("keyframe/key")
        key.set("qpos", vec(np.delete(np.fromstring(key.get("qpos"), sep=" "), [12, 18])))
    m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    robot = Drive(model=m)
    np.testing.assert_allclose(locked_inertia(robot), locked_inertia(ref), atol=1e-8)
    for side in SIDES:
        for name, verts in parts.items():
            g = m.geom(side+"_"+name)
            if n:
                mesh = m.mesh(g.dataid[0])
                start = mesh.vertadr[0]
                v = m.mesh_vert[start:start+mesh.vertnum[0]]
                rot = np.empty(9)
                mj.mju_quat2Mat(rot, g.quat)
                actual = v @ rot.reshape(3, 3).T + g.pos
                np.testing.assert_allclose(np.min(np.linalg.norm(actual[:, None]-verts, axis=2), axis=0),
                                           0, atol=1e-6)
    return robot, parts


class RockerPlates(Plates):
    def __init__(self, robot, seconds, parts):
        super().__init__(robot, seconds)
        m = robot.model
        self.shanks = [m.body(s+"_shank").id for s in SIDES]
        self.drums = [np.flatnonzero((m.geom_bodyid == b) &
                      (m.geom_type == mj.mjtGeom.mjGEOM_CYLINDER)).item() for b in self.ankles]
        self.pads = [(parts[p], [m.body(s+"_"+p).id for s in SIDES]) for p in parts]
        self.extra = np.zeros((len(self.data), 2, 6))
        self.extra[:, :, 4] = np.inf
        # Local z points from ankle to knee, y is the knee hinge axis.
        z = -m.body_pos[self.ankles[0]].copy()
        z /= np.linalg.norm(z)
        self.axes = np.stack([np.cross([0, 1, 0], z), z], axis=1)

    def contact_observer(self, i, geom, pos, force):
        d = self.d
        e = self.extra[self.t-1, i]
        e[:3] += pos*force[2]
        # COM-based MuJoCo spatial velocity, shifted to the actual contact.
        b = self.m.geom_bodyid[geom]
        wx, wy, wz, vx, vy, _ = d.cvel[b]
        x, y, z = pos-d.subtree_com[self.m.body_rootid[b]]
        e[5] += max(0., -force[0]*(vx+wy*z-wz*y)-force[1]*(vy+wz*x-wx*z))

    def __call__(self, sample):
        super().__call__(sample)
        d = self.d
        e = self.extra[self.t-1]
        cop = e[:, :3]/np.maximum(self.data[self.t-1, :, :1], 1e-10)
        basis = d.xmat[self.shanks].reshape(2, 3, 3) @ self.axes
        e[:, :2] = np.einsum("ij,ijk->ik", cop-d.xpos[self.ankles], basis)*1000
        tilt = np.abs(d.geom_xmat[self.drums, 8])
        e[:, 3] = 1000*(d.geom_xpos[self.drums, 2] - .068*np.sqrt(np.maximum(0, 1-tilt**2)) - .0161*tilt)
        for verts, bodies in self.pads:
            z = (d.xmat[bodies, 6:] @ verts.T).min(axis=1)+d.xpos[bodies, 2]
            e[:, 4] = np.minimum(e[:, 4], z*1000)


def fit(path):
    # Positive upward normal: a convex rocker has its centre above the floor.
    def residual(p):
        return np.linalg.norm(path-p[:2], axis=1)-p[2]
    p = least_squares(residual, [0, 60, 130], bounds=([-5000, 0, 1], [5000, 5000, 5000])).x
    return dict(cx=p[0], cz=p[1], radius=p[2], rmse=np.sqrt(np.mean(residual(p)**2)),
                flat_rmse=path[:, 1].std())


def metrics(obs, row):
    dt = obs.m.opt.timestep
    x = np.concatenate([obs.data, obs.extra], axis=2)[round(2/dt):]
    fz = x[:, :, 0].sum(axis=1)
    row.update(weight_error=abs(fz.mean()/(-obs.m.opt.gravity[2]*obs.m.body_mass.sum())-1),
               drum_share=x[:, :, 19].sum()/fz.sum(), drum_min=x[:, :, 23].min(),
               slip_W=x[:, :, 25].sum(axis=1).mean(), clearance=x[:, :, 24].max(axis=0).mean())
    assert row["weight_error"] < .025
    if row["task"] != "forward":
        return
    cycles, paths = [], []
    for leg in x.transpose(1, 0, 2):
        for st, sw in strides(leg, dt):
            late = st[int(.75*len(st)):]
            ok = st[:, 0] >= 4
            path = st[ok, 20:22]
            paths.append(np.column_stack([np.interp(np.linspace(0, len(st)-1, 101), np.where(ok)[0], y)
                                          for y in path.T]))
            # Total variation after a 20 ms box filter, rather than solver chatter.
            cop = st[ok, 4]
            smooth = np.convolve(cop, np.ones(10)/10, mode="valid")
            cycles.append(dict(peak=st[:, 0].max(), impulse20=st[:10, 0].sum()*dt,
                               impulse50=st[:25, 0].sum()*dt,
                               loading=np.diff(np.r_[0, st[:25, 0]]).max()/dt/1000,
                               cop_travel=np.abs(np.diff(smooth)).sum(),
                               cop_late=np.average(late[:, 4], weights=late[:, 0]),
                               net=late[:, 1].sum()*dt, ankle=np.sqrt(np.mean(late[:, 13]**2)),
                               knee=np.sqrt(np.mean(late[:, 12]**2)),
                               com=np.ptp(np.r_[st[:, 7], sw[:, 7]])))
    assert len(cycles) >= 10
    row.update({k: np.mean([r[k] for r in cycles]) for k in cycles[0]})
    row["strides"] = len(cycles)
    if row["stage"] in ("base", "matched"):
        row["path"] = np.mean(paths, axis=0).round(4).tolist()


def init():
    global actor, ref
    actor = load(SIM/"policies/v7_warp_150m")
    ref = Drive()


def run(job):
    stage, shape, n, rigid, task, speed, pushes, seconds, seeds = job
    robot, parts = build(shape, rigid, n)
    bind(actor, robot)
    TASKS["forward"] = [speed, 0, 0]
    actor.cfg.episode_length = round(seconds/actor.env.dt)
    rows = []
    for seed in seeds:
        ep = actor.new_episode(seed)
        ep["stepping"] = float(task != "stand")
        if not pushes:
            ep["pushes"][:] = 0
        obs = RockerPlates(robot, seconds, parts)
        r, _ = trial(actor, robot, ep, task, observe=obs)
        row = dict(stage=stage, shape=shape, n=n, rigid=rigid, seed=seed, task=task,
                   cmd=TASKS[task], pushes=pushes, seconds=r["seconds"], failure=r["failure"],
                   overspeed=r["overspeed"], contacts=r["interleg_proxy_ticks"],
                   flex=obs.data[:obs.t, :, 5].max())
        if not r["failure"] and not r["overspeed"]:
            row.update(watts=r["energy"]["average_W"], velocity=r["velocity"])
            metrics(obs, row)
        rows.append(row)
    return rows


def jobs(stage):
    if stage == "base":
        for rigid in (False, True):
            for n in (0, 8):
                yield stage, FLAT, n, rigid, "forward", .30, False, 20, range(8)
    elif stage == "screen":
        for radius in RADII:
            for shape in [(radius, 30, 0, 0), (0, 0, radius, 30), (radius, 30, radius, 30)]:
                yield stage, shape, 8, False, "forward", .30, False, 20, range(8)
        for radius in (350, 400, 500, 750, 1000):
            for rigid in (False, True):
                yield stage, (radius, -1, radius, -1), 16, rigid, "forward", .30, False, 20, range(8)
    elif stage == "refine":
        for length in (15, 40):
            for radius in (100, 200, 500):
                for shape in ((radius, length, 0, 0), (0, 0, radius, length)):
                    yield stage, shape, 8, False, "forward", .30, False, 20, range(8)
        for shape in ((100, 15, 125, 30), (500, 15, 125, 30), (500, 30, 125, 30),
                      (200, 15, 100, 40)):
            for rigid in (False, True):
                yield stage, shape, 8, rigid, "forward", .30, False, 20, range(8)
    elif stage == "resolution":
        for shape in ((125, 30, 0, 0), (0, 0, 125, 30), (500, 15, 125, 30), (100, 15, 125, 30)):
            for n in (4, 16, 32):
                yield stage, shape, n, False, "forward", .30, False, 20, range(8)
    elif stage == "dual":
        for n in (4, 16, 32):
            yield stage, DUAL, n, False, "forward", .30, False, 20, range(8)
    elif stage == "isolate":
        for shape in ((200, 15, 0, 0), RIGID_TIP, TIP, DUAL):
            for n in (8, 16, 32):
                if shape == DUAL and n == 8:
                    continue  # already in refine
                yield stage, shape, n, True, "forward", .30, False, 20, range(8)
    elif stage in ("matched", "validation", "tip_matched", "tip_validation", "long_matched", "long_validation"):
        cases = [(RIGID_TIP, stage.startswith("tip_"))] if "_" in stage else FINALISTS
        for shape, rigid in cases:
            speed = (.30 if shape == FLAT else .275) if rigid else .262
            if stage.endswith("matched"):
                yield stage, shape, 16, rigid, "forward", speed, False, 20, range(10, 18)
            else:
                for start in (20, 24, 60):
                    yield stage, shape, 16, rigid, "forward", .30, True, 20, range(start, start+4)
                for task in ("turn", "side", "stand", "reverse"):
                    yield stage, shape, 16, rigid, task, .30, True, 15, range(28, 32)


def read(stage):
    return json.loads((REPORT/f"v7_rocker_{stage}.json").read_text())


def summarize(rows):
    """Aggregate repeats of one task/geometry/command."""
    good = [r for r in rows if "watts" in r]
    s = dict(valid=len(good), total=len(rows), limit=sum(r["flex"] >= 35 for r in rows),
             contacts=sum(bool(r["contacts"]) for r in rows), flex=max(r["flex"] for r in rows))
    if not good:
        return s
    for k in ("watts", "peak", "impulse20", "impulse50", "loading", "ankle", "knee", "com",
              "cop_late", "cop_travel", "clearance", "slip_W", "net", "drum_share"):
        if k in good[0]:
            s[k] = np.mean([r[k] for r in good])
    s["speed"] = np.mean([r["velocity"][0] for r in good])
    s["yaw_error"] = np.mean([abs(r["velocity"][2]-r["cmd"][2]) for r in good])
    s["drum_min"] = min(r["drum_min"] for r in good)
    if good[0]["task"] == "forward" and s["speed"] > 0:
        s["Wh_km"] = s["watts"]/(3.6*s["speed"])
    if "path" in good[0]:
        s.update(fit(np.mean([r["path"] for r in good], axis=0)))
    return s


def groups(rows):
    grouped = {}
    for r in rows:
        key = (tuple(r["shape"]), r["n"], r["rigid"], r["task"], r["pushes"])
        grouped.setdefault(key, []).append(r)
    return {key: summarize(g) for key, g in grouped.items()}


STAGES = ("base", "screen", "refine", "resolution", "dual", "matched", "validation",
          "isolate", "tip_matched", "tip_validation", "long_matched", "long_validation")


def report():
    import matplotlib.pyplot as plt

    summary = []
    for stage in STAGES:
        for (shape, n, rigid, task, pushes), s in groups(read(stage)).items():
            summary.append(dict(stage=stage, shape=shape, facets=n, rigid=rigid, task=task,
                                pushes=pushes, **s))
    (REPORT/"v7_rocker_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), layout="constrained")
    teal, rust, blue = "#006f70", "#ae4829", "#485596"
    ax = axes[0, 0]
    for rigid, color, label in [(False, teal, "Hinged"), (True, rust, "Rigid")]:
        g = [r for r in read("base") if r["rigid"] == rigid and not r["n"]]
        path = np.mean([r["path"] for r in g], axis=0)
        f = fit(path)
        xx = np.linspace(path[:, 0].min(), path[:, 0].max(), 160)
        ax.plot(xx, f["cz"]-np.sqrt(f["radius"]**2-(xx-f["cx"])**2), "--", color=color)
        ax.scatter(*path.T, color=color, s=8, label=f"{label} · R {f['radius']:.0f} mm")
    ax.set(title="Flat sole · pressure path in the shank frame", xlabel="Forward from ankle (mm)",
           ylabel="Height relative to ankle (mm)", aspect="equal")
    ax.legend(frameon=False, loc="upper right", fontsize=9)
    ax = axes[0, 1]
    for idx, (name, color) in enumerate([("Heel", rust), ("Toe", teal)]):
        tests = [s for s in summary if s["stage"] == "screen" and s["shape"][2*idx+1] == 30
                 and s["shape"][2-2*idx] == 0 and s["valid"] == 8]
        ax.plot([s["shape"][idx*2] for s in tests], [s["peak"] for s in tests], "o-", color=color, label=name)
    ax.axhline(summary[0]["peak"], color="#222", ls=":", label="Flat")
    ax.set(title="Hinged foot · round the last 30 mm at one end",
           xlabel="Physical radius (mm) · only 8/8 finishes shown", ylabel="Mean peak vertical force (N)")
    ax.legend(frameon=False)
    names = ["Flat", "Toe curve", "Dual curve"]
    for ax, key, title, unit in [(axes[1, 0], "Wh_km", "Matched speed · estimated energy", "Wh/km"),
                                 (axes[1, 1], "net", "Matched speed · last quarter of stance", "Forward impulse (N·s)")]:
        for rigid, color, label in [(False, teal, "Hinged"), (True, rust, "Rigid")]:
            values = [next(s[key] for s in summary if s["stage"].endswith("matched")
                           and s["shape"] == shape and s["rigid"] == rigid)
                      for shape in (FLAT, RIGID_TIP, DUAL)]
            ax.plot(values, "o", color=color, label=label, ms=8)
            for i, v in enumerate(values):
                ax.annotate(f"{v:.2f}", (i, v), xytext=(10 if rigid else -10, -4), textcoords="offset points",
                            ha="left" if rigid else "right", color=color)
        ax.set(title=title, xticks=range(3), xticklabels=names, ylabel=unit, xlim=(-.5, 2.5))
        ax.margins(y=.14)
    axes[1, 0].legend(frameon=False, ncol=2)
    axes[1, 1].axhline(0, color="#333", ls=":")
    for ax in axes.flat:
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.18)
    fig.suptitle("Dodo v7   |   Does a curved sole improve rollover?", fontsize=16)
    fig.supxlabel("Matched speeds ≈0.248 m/s. Toe: R100 over 40 mm. Dual adds heel R200 over 15 mm. Same profiles on both feet.", fontsize=10)
    fig.savefig(REPORT/"v7_rocker.png", dpi=160)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("stage", nargs="+", choices=(*STAGES, "plot"))
    p.add_argument("--workers", type=int, default=5)
    args = p.parse_args()
    with ProcessPoolExecutor(args.workers, initializer=init) as pool:
        for stage in args.stage:
            if stage == "plot":
                report()
                continue
            rows = [r for batch in pool.map(run, jobs(stage)) for r in batch]
            assert rows
            (REPORT/f"v7_rocker_{stage}.json").write_text(json.dumps(rows, allow_nan=False)+"\n")
            print("shape, resolution, locked, task, pushes: valid speed Wh/km N Ns20 Ns50 ankle yaw drum_share radius RMSE")
            for key, s in groups(rows).items():
                print(key, *(round(s[k], 4) for k in ("valid", "speed", "Wh_km", "peak", "impulse20",
                            "impulse50", "ankle", "yaw_error", "drum_share", "radius", "rmse") if k in s))
