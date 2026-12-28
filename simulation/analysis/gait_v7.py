"""Virtual force plates and energy measurements for Dodo v7, native MuJoCo."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json

import numpy as np

from compare_v7_toes import rigid_foot
from replay_v7 import Drive, SIM, TASKS, bind, load, mj, trial


REPORT = SIM / "reports"
CACHE = SIM / "results/local/gait_v7"
CASES = {"rigid": .30, "pliant": .30, "matched": .26}
SIDES = ("left", "right")
JOINTS = ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle")
FIELDS = ["Fz_N", "Fx_N", "Fy_N", "toe_N", "cop_mm", "flex_deg", "spring_mJ",
          "com_z_mm", "leg_mm"] + [j+"_"+unit for unit in ("Nm", "W") for j in JOINTS] + ["proxy_N"]


class Plates:
    """mj_step leaves contact forces and Cartesian transforms at pre-integration time."""
    contact_observer = None
    def __init__(self, robot, seconds):
        self.m = m = robot.model
        self.d = robot.data
        self.floor = m.geom("floor").id
        self.parts = {m.geom(f"{s}_{p}").id: (i, j) for i, s in enumerate(SIDES)
                      for j, p in enumerate(("foot", "toe"))}
        self.ankles = [m.body(s+"_foot").id for s in SIDES]
        self.hips = [m.body(s+"_thigh").id for s in SIDES]
        self.toes = [m.joint(s+"_toe_pitch").qposadr[0] for s in SIDES] if m.nv == 18 else []
        self.q = np.zeros(2)
        self.k = robot.params["toe_stiffness"]
        self.t = 0
        self.data = np.zeros((round(seconds/robot.dt), 2, len(FIELDS)))

    def __call__(self, sample):
        d = self.d
        x = self.data[self.t]
        self.t += 1
        fwd = d.xmat[1, [0, 3]]
        fwd /= np.linalg.norm(fwd)
        ankle = d.xpos[self.ankles]
        wrench = np.empty(6)
        for n, c in enumerate(d.contact):
            a, b = c.geom
            if self.floor not in (a, b):
                continue
            geom = b if a == self.floor else a
            part = self.parts.get(geom)
            if part is None:
                body = self.m.body(self.m.geom_bodyid[geom]).name
                i, toe = SIDES.index(body.split("_")[0]), False
            else:
                i, toe = part
            mj.mj_contactForce(self.m, d, n, wrench)
            force = c.frame.reshape(3, 3).T @ wrench[:3]
            if b == self.floor:
                force *= -1
            fx, fy, fz = force
            if self.contact_observer is not None:
                self.contact_observer(i, geom, c.pos, force)
            if part is None:
                x[i, -1] += fz
            x[i, 0] += fz
            x[i, 1] += force[:2] @ fwd
            x[i, 2] += fy*fwd[0] - fx*fwd[1]
            x[i, 3] += fz * toe
            x[i, 4] += fz * ((c.pos[:2]-ankle[i, :2]) @ fwd) * 1000
        x[:, 4] /= np.maximum(x[:, 0], 1e-10)
        x[:, 5] = -np.degrees(self.q)
        x[:, 6] = 500*self.k*self.q**2
        if self.toes:
            self.q = d.qpos[self.toes]
        x[:, 7] = d.subtree_com[1, 2] * 1000
        x[:, 8] = np.linalg.norm(d.xpos[self.hips]-ankle, axis=1)*1000
        x[:, 9:14] = sample.torque.reshape(2, 5)
        x[:, 14:19] = (sample.torque*sample.velocity).reshape(2, 5)


def record(case):
    no_drum = case.endswith("_pads")
    config = case.removesuffix("_pads")
    actor = load(SIM/"policies/v7_warp_150m")
    actor.cfg.episode_length = round(20/actor.env.dt)
    TASKS["forward"][0] = CASES[config]
    robot = rigid_foot() if config == "rigid" else Drive()
    bind(actor, robot)
    m = robot.model
    if no_drum:
        for side in SIDES:
            drum, = np.where((m.geom_bodyid == m.body(side+"_foot").id) &
                             (m.geom_type == mj.mjtGeom.mjGEOM_CYLINDER))[0]
            m.geom_conaffinity[drum] &= ~1  # Floor bit only; retain inter-leg collisions.
    weight = -m.opt.gravity[2]*m.body_mass.sum()
    for seed in range(8):
        ep = actor.new_episode(seed)
        ep["stepping"] = 1.
        ep["pushes"][:] = 0
        plates = Plates(robot, 20)
        row, _ = trial(actor, robot, ep, "forward", observe=plates)
        assert not row["failure"] and not row["overspeed"] and plates.t == len(plates.data)
        energy = row["energy"]
        standby = energy["auxiliary_W"] + m.nu*energy["loads"]["driver_idle_W"]
        np.savez_compressed(CACHE/f"{case}_{seed}.npz", data=plates.data, fields=FIELDS,
                            dt=robot.dt, weight=weight, speed=row["velocity"][0],
                            watts=energy["average_W"], standby=standby)
    return case


def strides(x, dt):
    # Ignore short force dropouts and isolated transients when locating events.
    loaded = x[:, 0] >= 4
    edges = np.diff(np.r_[0, loaded, 0])
    intervals = []
    for a, b in zip(np.where(edges == 1)[0], np.where(edges == -1)[0]):
        if intervals and (a-intervals[-1][1])*dt <= .02:
            intervals[-1][1] = b
        else:
            intervals.append([a, b])
    intervals = [(a, b) for a, b in intervals if (b-a)*dt > .15]
    for (a, b), (c, _) in zip(intervals, intervals[1:]):
        if a == 0 or (c-b)*dt < .08 or not .45 < (c-a)*dt < 1.3:
            continue
        yield x[a:b], x[b:c]


def analyze(case, seed):
    f = np.load(CACHE/f"{case}_{seed}.npz")
    dt, weight, speed, watts, standby = (float(f[k]) for k in ("dt", "weight", "speed", "watts", "standby"))
    data = f["data"][round(2/dt):]
    total = data[:, :, 0].sum(axis=1)
    assert np.isfinite(data).all() and abs(total.mean()/weight-1) < .01
    assert np.all(data[:, :, 0] >= -1e-6)
    stats = dict(speed=speed, watts=watts, gross_COT=watts/(weight*speed),
                 net_COT=(watts-standby)/(weight*speed), weight_N=weight,
                 mean_Fz_N=total.mean(), proxy_peak_N=data[:, :, -1].max(),
                 proxy_share=data[:, :, -1].sum()/total.sum(),
                 toe_share=data[:, :, 3].sum()/total.sum(),
                 toe_loaded_fraction=(data[:, :, 3] >= 4).mean(),
                 loaded_fraction=(data[:, :, 0] >= 4).mean())
    for j, name in enumerate(JOINTS):
        power = data[:, :, 14+j]
        stats[name+"_positive_W"] = np.maximum(power, 0).sum(axis=1).mean()
        stats[name+"_absorbed_W"] = -np.minimum(power, 0).sum(axis=1).mean()
    cycles, curves = [], []
    for x in data.transpose(1, 0, 2):
        for st, sw in strides(x, dt):
            whole = np.vstack((st, sw))
            late = st[int(.75*len(st)):]
            s = dict(duty=len(st)/len(whole), stride_s=len(whole)*dt,
                     peak_Fz_N=st[:, 0].max(), late_peak_Fx_N=late[:, 1].max(),
                     late_net_Ns=late[:, 1].sum()*dt,
                     last_tenth_net_Ns=st[int(.9*len(st)):, 1].sum()*dt,
                     spring_at_off_mJ=st[-1, 6],
                     propulsion_Ns=np.maximum(st[:, 1], 0).sum()*dt,
                     braking_Ns=-np.minimum(st[:, 1], 0).sum()*dt,
                     cop_mm=np.average(st[:, 4], weights=st[:, 0]),
                     late_cop_mm=np.average(late[:, 4], weights=late[:, 0]),
                     late_toe_share=late[:, 3].sum()/late[:, 0].sum(),
                     flex_deg=whole[:, 5].max(), spring_mJ=whole[:, 6].max(),
                     com_range_mm=np.ptp(whole[:, 7]), mid_leg_mm=st[len(st)//2, 8],
                     off_leg_mm=st[-1, 8])
            for phase, block in (("stance", st), ("swing", sw), ("late", late)):
                for j, name in enumerate(JOINTS):
                    s[f"{phase}_{name}_rms_Nm"] = np.sqrt(np.mean(block[:, 9+j]**2))
                    s[f"{phase}_{name}_peak_Nm"] = abs(block[:, 9+j]).max()
                    s[f"{phase}_{name}_work_J"] = block[:, 14+j].sum()*dt
            cycles.append(s)
            curves.append(np.vstack([block[np.linspace(0, len(block)-1, count).round().astype(int)]
                                     for block, count in ((st, 140), (sw, 60))]))
    assert len(cycles) >= 25, (case, seed, len(cycles))
    stats.update({k: np.mean([s[k] for s in cycles]) for k in cycles[0]})
    stats["strides"] = len(cycles)
    # Do not assign a centre of pressure during flight or tiny contact loads.
    arr = np.array(curves)
    arr[:, :, 4][arr[:, :, 0] < 4] = np.nan
    avg = np.mean(np.nan_to_num(arr), axis=0)
    avg[:, 4] = np.nansum(arr[:, :, 4], axis=0)/np.maximum(1, np.isfinite(arr[:, :, 4]).sum(axis=0))
    avg[140:, 4] = np.nan
    return stats, avg


def plot(curves):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(4, 3, figsize=(13, 11), layout="constrained", sharex=True)
    panels = [(0, "Vertical force · N"), (1, "Forward force · N"), (3, "Toe vertical force · N"),
              (4, "Pressure centre ahead of ankle · mm"), (5, "Toe flexion · °"), (6, "Toe spring energy · mJ"),
              (13, "Ankle torque · N m"), (18, "Ankle mechanical power · W"), (7, "Whole-body CoM height · mm"),
              (12, "Knee torque · N m"), (17, "Knee mechanical power · W"), (8, "Hip–ankle distance · mm")]
    styles = [("rigid", "#a44b23", "-", "Rigid · 0.247 m/s"),
              ("pliant", "#006c74", "-", "Pliant · 0.283 m/s"),
              ("matched", "#424b9c", "--", "Pliant · 0.244 m/s")]
    for ax, (i, title) in zip(axes.flat, panels):
        ax.axvspan(70, 100, color="#eef2f6")
        ax.axvline(70, color="#82909f", lw=.8)
        for case, color, ls, label in styles:
            ax.plot(np.arange(200)/2, curves[case][:, i], ls, color=color, lw=1.6, label=label)
        ax.set(title=title, xlim=(0, 100), xticks=[0, 25, 50, 70, 100])
        ax.spines[["top", "right"]].set_visible(False)
        ax.grid(axis="y", alpha=.2)
    axes[1, 2].legend(frameon=False, loc="upper left", fontsize=9)
    fig.suptitle("Dodo v7   |   Force and work through a stride", fontsize=18)
    fig.supxlabel("Normalized stride (%)     ·     touchdown at 0     ·     toe-off aligned at 70     ·     swing shaded", fontsize=11)
    fig.savefig(REPORT/"v7_gait.png", dpi=160)


def report():
    results, curves = {}, {}
    for case in [*CASES, "rigid_pads", "pliant_pads"]:
        runs, lines = zip(*(analyze(case, i) for i in range(8)))
        means = {k: np.mean([r[k] for r in runs]) for k in runs[0]}
        if case.endswith("_pads"):
            assert means["proxy_peak_N"] == 0
        results[case] = dict(command=CASES[case.removesuffix("_pads")], means=means, seeds=runs)
        curves[case] = np.mean(lines, axis=0)
    (REPORT/"v7_gait.json").write_text(json.dumps(results, indent=2, allow_nan=False)+"\n")
    with (REPORT/"v7_gait_phase.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["case", "phase", "phase_fraction", *FIELDS])
        for case, line in curves.items():
            for i, row in enumerate(line):
                phase, fraction = ("stance", i/139) if i < 140 else ("swing", (i-140)/59)
                writer.writerow([case, phase, round(fraction, 5),
                                 *[round(a, 6) if np.isfinite(a) else "" for a in row]])
    plot(curves)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--record", action="store_true")
    parser.add_argument("--pads-only", action="store_true", help="Record just the drum sensitivity cases")
    args = parser.parse_args()
    if args.record or args.pads_only:
        CACHE.mkdir(parents=True, exist_ok=True)
        cases = [] if args.pads_only else list(CASES)
        with ProcessPoolExecutor(3) as pool:
            print(list(pool.map(record, cases + ["rigid_pads", "pliant_pads"])))
    report()
