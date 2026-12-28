"""Paired passive toe search. Run with the training venv from the repo root."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json

import numpy as np

from replay_v7 import Drive, SIM, TASKS, bind, load, trial


BASE = (.35, .025)
GRID = list(product((.05, .15, .25, .35, .55, .85), (.003, .008, .015, .025, .04, .065)))
TASKS["slow"] = [.1, 0, 0]
POLICY = "v7_warp_150m"
OUT = SIM / "reports"


class ToeDrive(Drive):
    def reset(self):
        super().reset()
        self.toes = [self.model.joint(side + "_toe_pitch").qposadr[0] for side in ("left", "right")]
        self.flex = 0.

    def step(self, target):
        sample = super().step(target)
        i, j = self.toes
        self.flex = max(self.flex, -self.data.qpos[i], -self.data.qpos[j])
        return sample


def init():
    global actor
    actor = load(SIM / "policies" / POLICY)


def run(job):
    (k, b), task, seed, pushes, seconds = job
    actor.cfg.episode_length = round(seconds / actor.env.dt)
    ep = actor.new_episode(seed)
    ep["stepping"] = float(task != "stand")
    if not pushes:
        ep["pushes"][:] = 0
    robot = ToeDrive(toe_stiffness=k, toe_damping=b)
    bind(actor, robot)
    r, _ = trial(actor, robot, ep, task)
    energy = r.pop("energy", {})
    return dict(k=k, b=b, task=task, seed=seed, pushes=pushes, flex_deg=float(np.degrees(robot.flex)),
                watts=energy.get("average_W"), peak_W=energy.get("peak_W"), **r)


def summarize(rows):
    out = []
    for k, b in sorted({(r["k"], r["b"]) for r in rows}):
        group = [r for r in rows if (r["k"], r["b"]) == (k, b)]
        ok = [r for r in group if r["watts"] is not None and r["velocity"][0] > 0]
        stats = dict(k=k, b=b, valid=len(ok), total=len(group),
                     contacts=sum(r["interleg_proxy_ticks"] > 0 for r in group),
                     flex=max(r["flex_deg"] for r in group))
        if ok:
            vx = np.array([r["velocity"][0] for r in ok])
            w = np.mean([r["watts"] for r in ok])
            stats.update(speed=vx.mean(), error=abs(vx-.3).mean(), watts=w, Wh_km=w/(3.6*vx.mean()),
                         clearance=np.mean([r["peak_clearance_mm"] for r in ok]),
                         sat=np.mean([r["saturation_pct"] for r in ok]))
        out.append(stats)
    return out


def evaluate(pool, name, jobs):
    rows = list(pool.map(run, jobs))
    stats = summarize([r for r in rows if r["task"] == "forward"])
    report = dict(policy=POLICY, commands=TASKS, forward=stats, episodes=rows)
    (OUT / f"v7_toe_{name}.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    return stats


def plot():
    import matplotlib.pyplot as plt

    grid, valid = [json.loads((OUT / f"v7_toe_{name}.json").read_text())["forward"]
                   for name in ("grid", "validation")]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.8), layout="constrained")
    ks, bs = (sorted({s[key] for s in grid}) for key in ("k", "b"))
    ax = axes[0]
    values = np.array([s["Wh_km"] for s in grid]).reshape(len(ks), len(bs))
    ax.imshow(values, cmap="YlGnBu", aspect="auto")
    for (i, j), val in np.ndenumerate(values):
        ax.text(j, i, f"{val:.2f}", ha="center", va="center",
                color="white" if val > 36.38 else "#172534")
    ax.set_xticks(range(len(bs)), bs)
    ax.set_yticks(range(len(ks)), ks)
    ax.set(title="Screening · Wh/km (lower is better)", xlabel="Damping (N·m·s/rad)",
           ylabel="Stiffness (N·m/rad)")
    ax = axes[1]
    ax.axhspan(35, 41, color="#fff0ea")
    ax.axhline(35, color="#bb4322", linestyle="--")
    ax.text(36.77, 35.25, "35° travel limit", color="#9f3614")
    for i, s in enumerate(valid):
        label = "Current" if (s["k"], s["b"]) == BASE else f'{s["k"]} / {s["b"]}'
        xy = s["Wh_km"], s["flex"]
        ax.scatter(*xy, s=60, color="#bb4322" if s["flex"] >= 35 else "#106c74")
        ax.annotate(label, xy, xytext=(0, -16 if i in (1, 4) else 10),
                    textcoords="offset points", ha="center", fontsize=9)
    ax.set(xlim=(36.73, 37.07), ylim=(28, 41), title="Validation · stiffness / damping",
           xlabel="Estimated battery energy (Wh/km)", ylabel="Maximum toe flexion (degrees)")
    fig.suptitle("Dodo v7  ·  0.30 m/s forward command  ·  fixed 150M policy", fontsize=15)
    fig.savefig(OUT / "v7_toe_sweep.png", dpi=160)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workers", type=int, default=5)
    parser.add_argument("--plot", action="store_true", help="Plot saved screening and validation results")
    parser.add_argument("--validate", nargs="+", help="k,b pairs; baseline included automatically")
    args = parser.parse_args()
    if args.plot:
        plot()
        raise SystemExit
    with ProcessPoolExecutor(args.workers, initializer=init) as pool:
        if args.validate:
            pairs = [BASE] + [tuple(map(float, s.split(","))) for s in args.validate]
            jobs = list(product(pairs, ["forward"], range(20, 28), [False, True], [20]))
            jobs += list(product(pairs, ["slow", "side", "reverse", "turn", "stand"], range(28, 32), [True], [15]))
            stats = evaluate(pool, "validation", jobs)
        else:
            stats = evaluate(pool, "grid", product(GRID, ["forward"], [0, 5], [False, True], [10]))
    print("k b valid contacts flex speed MAE W Wh/km clearance sat%")
    for s in sorted(stats, key=lambda s: (-s["valid"], s.get("Wh_km", np.inf))):
        print(*(round(s[key], 4) for key in ("k", "b", "valid", "contacts", "flex", "speed",
                                            "error", "watts", "Wh_km", "clearance", "sat") if key in s))
