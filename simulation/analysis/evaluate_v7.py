# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["mujoco==3.17.0", "numpy", "matplotlib"]
# ///
"""V7 loaded power baselines. Run `uv run simulation/analysis/evaluate_v7.py`."""
import argparse
from dataclasses import replace
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

MODELS = Path(__file__).resolve().parents[1] / "models"
sys.path.insert(0, str(MODELS))
from v7_drive import Drive
from actuator_power import Loads, power, runtime_min, summarize


def trace(robot, hz):
    """Unrestrained double support. Two seconds settle, ten measured."""
    robot.reset()
    m, d = robot.model, robot.data
    support = np.zeros(m.nv)
    for side in ("left", "right"):
        pt = d.site(side+"_foot").xpos.copy()
        pt[0] = d.subtree_com[1, 0]
        # Static feedforward estimate only; applyFT writes to our scratch
        # vector, never to qfrc_applied. Actual support comes from contacts.
        mj.mj_applyFT(m, d, -m.opt.gravity*m.body_mass.sum()/2, np.zeros(3),
                      pt, m.body(side+"_foot").id, support)
    bias = (d.qfrc_bias-support)[robot.dofs]
    direction = np.tile([0., 0., 1., -2., 1.], 2)
    samples, heights = [], []
    for i in range(round(12/robot.dt)):
        if i % round(.02/robot.dt) == 0:
            q = direction*.125*(1-np.cos(2*np.pi*hz*i*robot.dt))
            correction = 60*(q-d.qpos[robot.qpos])-2*d.qvel[robot.dofs]
            target = q + (bias+correction)/m.actuator_gainprm[:, 0]
        s = robot.step(target)
        if (d.qpos[2] < .38 or np.linalg.norm(d.qpos[:2]) > .025 or
                any(d.sensor(side+"_foot_floor_found").data[0] < 1 for side in ("left", "right"))):
            raise RuntimeError(f"Lost double support or posture at {d.time:.3f}s")
        if i >= round(2/robot.dt):
            samples.append(s)
            heights.append(d.qpos[2])
    if d.warning.number.any() or abs(d.time-12) > 1e-6:
        raise RuntimeError("Invalid simulation trace")
    return samples, float(np.ptp(heights)*1000)


def plot_trace(robot, samples, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    arrays = [np.stack([getattr(s, k) for s in samples]) for k in ("torque", "velocity", "current")]
    p = power(*arrays, robot.params, Loads())
    t = np.arange(len(samples))*robot.dt
    fig, (ax, knee) = plt.subplots(2, 1, figsize=(10, 5.6), sharex=True, layout="constrained")
    fig.suptitle("Dodo v7   /   1.5 knee bends per second, both feet planted", weight="bold")
    ax.plot(t, p["battery"], color="#006963", label="Battery draw")
    ax.fill_between(t, 0, p["available"], color="#ea9559", label="Unused braking power")
    ax.axhline(p["battery"].mean(), ls="--", color="#233047", label="Average draw")
    ax.set(ylabel="Power (W)", ylim=(0, 65))
    idx = robot.model.actuator("left_knee_pitch").id
    knee.plot(t, arrays[2][:, idx], color="#5953ab", label="Left knee Iq")
    knee.plot(t, p["battery"]/robot.params["bus_V"], color="#006963", label="Whole robot DC")
    knee.set(ylabel="Current (A)", xlabel="Time after settling (s)", xlim=(0, 2), ylim=(0, 9))
    for axis in (ax, knee):
        axis.legend(loc="upper center", frameon=False, ncol=3)
        axis.grid(alpha=.15)
        axis.spines[["right", "top"]].set_visible(False)
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=150)
    plt.close(fig)


def evaluate(folder, plot=None):
    robot = Drive(folder)
    source = json.loads((folder / "dodo_v7_manifest.json").read_text())
    results = dict(profile=source["profile"], battery_g=source["battery_g"],
                   mass_kg=source["total_kg"], params=robot.params, runs={})
    print(f'{source["profile"]}, {source["battery_g"]} g pack, {source["total_kg"]:.3f} kg')
    for hz in (0, .5, 1., 1.5):
        samples, travel = trace(robot, hz)
        if plot and hz == 1.5:
            plot_trace(robot, samples, plot)
        row = summarize(robot, samples)
        row["vertical_mm"] = travel
        row["runtime_min"] = {str(wh): runtime_min(row["average_W"], wh) for wh in (111, 133.2)}
        row["sensitivity_W"] = {
            name: summarize(robot, samples, config)["average_W"] for name, config in (
                ("low_aux", Loads(peripheral_W=1, driver_idle_W=.4)),
                ("high_aux", Loads(peripheral_W=3, driver_idle_W=1.5)),
                ("shared_bus", replace(Loads(), recovery=1)))}
        results["runs"][str(hz)] = row
        print(f'{hz:3.1f} Hz, {travel:4.1f} mm, avg {row["average_W"]:.2f} W, '
              f'peak {row["peak_W"]:.2f} W / {row["peak_A"]:.2f} A, '
              f'copper {row["copper_W"]:.2f} W, available DC {row["available_W"]:.3f} W')
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model-dir", type=Path, default=MODELS)
    parser.add_argument("--json", type=Path, help="Save full per-joint statistics")
    parser.add_argument("--plot", type=Path, help="Render the 1.5 Hz power and current trace")
    args = parser.parse_args()
    result = evaluate(args.model_dir, args.plot)
    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
