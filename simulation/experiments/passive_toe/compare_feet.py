"""Paired CPU v6 benchmarks. Run with --help. Requires numpy, mujoco and matplotlib."""

import argparse
import csv
import itertools
import json
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco as mj
import numpy as np

MODELS = Path(__file__).resolve().parents[2] / "models"
SIDES = ("left", "right")
TESTS = ("standing", "push", "shift", "transition")
DT = 0.001


def ramp(x):
    x = min(1.0, max(0.0, x))
    return x * x * (3 - 2 * x)


def trial(job):
    args, test, index, k, b = job
    rng = np.random.default_rng([args.seed, index])
    angle = rng.uniform(0, 2 * math.pi)
    force = args.push * rng.uniform(0.5, 1.5) if test == "push" else 0.0
    sign = 1 if index % 2 == 0 else -1
    swing = int(sign > 0)
    label = f"k{k:g}_b{b:g}" if k else "rigid"
    m = mj.MjModel.from_xml_path(
        str(MODELS / ("dodo_v6_passive_toe.xml" if k else "dodo_v6.xml"))
    )
    m.opt.timestep = DT
    # Integrate damping implicitly even for the low-inertia toe at b=0.08.
    m.opt.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    m.opt.iterations = 20
    d = mj.MjData(m)
    mj.mj_resetDataKeyframe(m, d, m.key("home").id)
    toes = [m.joint(s + "_toe_pitch").id for s in SIDES] if k else []
    for j in toes:
        m.jnt_stiffness[j] = k
        m.dof_damping[m.jnt_dofadr[j]] = b
    joints = m.actuator_trnid[:, 0]
    q = m.jnt_qposadr[joints]
    v = m.jnt_dofadr[joints]
    assert len(set(joints)) == 10 and not set(toes).intersection(joints)
    rolls = [m.actuator(s + "_hip_roll").id for s in SIDES]
    bend = [
        m.actuator(SIDES[swing] + "_" + name + "_pitch").id
        for name in ("hip", "knee", "ankle")
    ]
    torso = m.body("torso").id
    floor = m.geom("floor").id
    feet = [m.body(s + "_foot").id for s in SIDES]
    parts = {
        m.geom(s + "_" + part).id: (i, part == "toe")
        for i, s in enumerate(SIDES)
        for part in (["foot", "toe"] if k else ["foot"])
    }
    swing_geoms = [g for g, (side, _) in parts.items() if side == swing]
    impulse = np.zeros(4)
    mj.mj_forward(m, d)
    weight = m.body_mass.sum() * 9.81
    # Static preload for nominal double support at the home COM.
    jac = np.zeros((3, m.nv))
    preload = d.qfrc_bias[v].copy()
    for i, foot in enumerate(feet):
        mj.mj_jac(
            m, d, jac, None, np.array([d.subtree_com[0, 0], d.xpos[foot, 1], 0.0]), foot
        )
        preload -= weight * 0.5 * jac[2, v]
    d.qvel[:2] = rng.normal(0, args.jitter, 2)
    target = d.ctrl.copy()
    sums = np.zeros(10)
    peak = slip = stored = returned = peak_energy = peak_angle = hold = best = 0.0
    previous = np.zeros(2)
    wrench = np.empty(6)
    velocity = np.empty(6)
    rows = []
    fallen = False
    for step in range(round(args.duration / DT)):
        t = step * DT
        shift = 0.0
        if test == "shift":
            shift = (
                sign
                * 0.12
                * math.sin(math.pi * max(0, t - 0.5))
                * ramp((t - 0.5) / 0.5)
            )
        if test == "transition":
            shift = sign * 0.41 * ramp((t - 0.5) / 1.5)
            target[bend] = np.array([0.27, -0.54, 0.27]) * ramp((t - 2) / 0.5)
        target[rolls] = -shift
        if force and 1 <= t < 1.15:
            d.xfrc_applied[torso, :2] = force * np.array(
                [math.cos(angle), math.sin(angle)]
            )
        else:
            d.xfrc_applied[torso, :2] = 0
        # Outer PD expressed as references for the unchanged v6 position servos.
        tau = preload + 160 * (target - d.qpos[q]) - 3 * d.qvel[v]
        d.ctrl[:] = d.qpos[q] + (tau + d.qvel[v]) / m.actuator_gainprm[:, 0]
        angles = np.zeros(2)
        for i, j in enumerate(toes):
            angles[i] = -d.qpos[m.jnt_qposadr[j]]
        if np.max(abs(angles)) > math.radians(40):
            raise RuntimeError(f"Toe limit exceeded by >5 degrees at {t}s in {label}")
        energy = 0.5 * k * angles**2
        peak_energy = max(peak_energy, energy.sum())
        peak_angle = max(peak_angle, np.degrees(abs(angles).max()))
        stored += np.maximum(energy - previous, 0).sum()
        returned += np.maximum(previous - energy, 0).sum()
        previous = energy
        mj.mj_step(m, d)
        if (
            d.time < t
            or not np.isfinite(d.qpos).all()
            or any(w.number for w in d.warning)
        ):
            raise RuntimeError(f"MuJoCo instability {label} {test} {index} at {t}")
        peak = max(peak, abs(d.actuator_force).max())
        sums += d.actuator_force**2
        loads = np.zeros(4)
        moment = np.zeros(2)
        sliding = 0.0
        for n, c in enumerate(d.contact):
            a, g = map(int, c.geom)
            if g == floor:
                a, g = g, a
            if a != floor or g not in parts:
                continue
            mj.mj_contactForce(m, d, n, wrench)
            f = wrench[0]
            if f <= 0:
                continue
            side, toe = parts[g]
            foot = feet[side]
            if not k:
                toe = (c.pos - d.xpos[foot]) @ d.xmat[foot].reshape(3, 3)[:, 0] >= 0.06
            loads[2 * side + int(toe)] += f
            moment += f * c.pos[:2]
            body = m.geom_bodyid[g]
            mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, body, velocity, 0)
            x, y, z = c.pos - d.xipos[body]
            wx, wy, wz, vx, vy, _ = velocity
            sliding += f * math.hypot(vx + wy * z - wz * y, vy + wz * x - wx * z)
        total = loads.sum()
        impulse += loads * DT
        cop = moment / total if total else [np.nan, np.nan]
        if total:
            slip += DT * sliding / total
        fallen = bool(d.qpos[2] < 0.25 or d.xmat[torso, 8] < 0.707)
        if test == "transition" and t >= 2 and not fallen:
            support = loads.reshape(2, 2).sum(axis=1)
            clearance = min(
                d.geom_xpos[g, 2] - abs(d.geom_xmat[g, 6:]) @ m.geom_size[g]
                for g in swing_geoms
            )
            hold = (
                hold + DT
                if clearance > 0.002
                and support[swing] < 1
                and support[1 - swing] > 0.8 * weight
                else 0
            )
            best = max(best, hold)
        if step % 10 == 0 or fallen:
            rows.append(
                [
                    t,
                    *cop,
                    *loads,
                    *np.degrees(angles),
                    energy.sum(),
                    slip,
                    d.xpos[torso, 2],
                    d.subtree_com[0, 1],
                    *d.actuator_force,
                ]
            )
        if fallen:
            break
    rms2 = sums / (step + 1)
    if index == 0 or args.all_traces:
        with (args.out / f"{test}_{label}_{index}.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(
                "time_s cop_x_m cop_y_m left_rear_N left_toe_N right_rear_N right_toe_N left_deg right_deg energy_J slip_m height_m com_y_m".split()
                + [m.actuator(i).name + "_Nm" for i in range(10)]
            )
            writer.writerows(rows)
    return dict(
        test=test,
        model=label,
        trial=index,
        k=k,
        b=b,
        push_N=force,
        angle_rad=angle,
        seconds=d.time,
        fall=int(fallen),
        success=int(not fallen and best >= 0.24999) if test == "transition" else "",
        hold_s=best,
        peak_Nm=peak,
        rms_Nm=np.sqrt(rms2.mean()),
        copper_W=args.resistance * rms2.sum() / (args.kt * 8 * args.efficiency) ** 2,
        slip_mm=1000 * slip,
        peak_deg=peak_angle,
        peak_J=peak_energy,
        stored_J=stored,
        returned_J=returned,
        rear_N=impulse[::2].sum() / d.time,
        toe_N=impulse[1::2].sum() / d.time,
    )


def save_csv(path, records):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


def report(args, results):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    out = args.out
    summary = []
    for (test, label), group in itertools.groupby(
        results, key=lambda r: (r["test"], r["model"])
    ):
        rows = list(group)
        row = dict(test=test, model=label, n=len(rows))
        for field in list(rows[0])[7:]:
            row[field] = (
                np.mean([r[field] for r in rows]) if rows[0][field] != "" else ""
            )
        summary.append(row)
    save_csv(out / "summary.csv", summary)
    lines = [
        "# V6 foot comparison",
        f"MuJoCo {mj.__version__}, {DT*1000:g} ms implicitfast step, 20 solver iterations. Parameters in config.json.",
        "Matched home pose, initial horizontal velocity noise (m/s per axis) and disturbances by trial. Shared outer PD with static gravity preload. No learned policy. The split also changes inertia and contact geometry.",
        "Push at 1 s for 150 ms, random horizontal direction and 0.5–1.5 times nominal N. Shift uses a 0.5 Hz hip roll. Transition shifts then flexes the swing leg at 2 s, alternating sides across trials.",
        "Fall = torso below 250 mm or tilted beyond 45°. Success requires no fall and at least 250 ms continuous swing clearance above 2 mm with <1 N swing and >80% weight on stance. This measures brief liftoff, not sustained walking.",
        "Trial means through fall or timeout. Peak is maximum absolute torque across motors per trial, RMS pools motors and time. Copper W sums R·(torque / (8 × efficiency × Kt))² across motors. Assumed effective resistance, torque constant and efficiency are illustrative.",
        "Slip integrates load-weighted tangential contact speed. CoP uses normal loads. Rigid toe load assigns contacts in the front 50 mm to the toe. Stored and returned J sum rises and drops of elastic energy, including energy subsequently dissipated. Trace plots show trial 0 at 100 Hz.",
        "",
        "| Test | Model | Fall % | Success % | Peak Nm | RMS Nm | Copper W | Slip mm | Peak ° | Stored J | Returned J | Rear N | Toe N |",
        "|---|---|" + "---:|" * 11,
    ]
    for r in summary:
        success = "—" if r["success"] == "" else f'{100*r["success"]:.1f}'
        lines.append(
            f'| {r["test"]} | {r["model"]} | {100*r["fall"]:.1f} | {success} | '
            + " | ".join(
                f"{r[f]:.4g}"
                for f in "peak_Nm rms_Nm copper_W slip_mm peak_deg stored_J returned_J rear_N toe_N".split()
            )
            + " |"
        )
    for test in dict.fromkeys(r["test"] for r in summary):
        subset = [r for r in summary if r["test"] == test]
        fig, axes = plt.subplots(3, 2, figsize=(11, 8), layout="constrained")
        for r in subset:
            if len(subset) > 2 and r["model"] not in ("rigid", "k0.8_b0.04"):
                continue
            data = np.loadtxt(
                out / f'{test}_{r["model"]}_0.csv', delimiter=",", skiprows=1, ndmin=2
            ).T
            for ax, y, title in zip(
                axes.flat,
                [
                    data[1],
                    data[2],
                    data[3] + data[5],
                    data[4] + data[6],
                    np.maximum(abs(data[7]), abs(data[8])),
                    1000 * data[10],
                ],
                [
                    "CoP x (m)",
                    "CoP y (m)",
                    "Rear (N)",
                    "Toe (N)",
                    "Max toe angle (deg)",
                    "Slip (mm)",
                ],
            ):
                ax.plot(data[0], y, label=r["model"])
                ax.set(xlabel="Time (s)", ylabel=title)
        axes[0, 0].legend()
        fig.savefig(out / f"{test}.png")
        plt.close(fig)
        lines.extend(["", f"![{test}]({test}.png)"])
        if len(subset) > 2:
            fig, axes = plt.subplots(2, 2, figsize=(9, 6), layout="constrained")
            for ax, key in zip(
                axes.flat,
                [
                    "success" if test == "transition" else "fall",
                    "rms_Nm",
                    "slip_mm",
                    "peak_deg",
                ],
            ):
                grid = np.array([r[key] for r in subset[1:]]).reshape(len(K), len(B))
                im = ax.imshow(grid, aspect="auto")
                ax.set(
                    xticks=range(len(B)),
                    xticklabels=B,
                    yticks=range(len(K)),
                    yticklabels=K,
                    xlabel="Damping",
                    ylabel="Stiffness",
                    title=key,
                )
                fig.colorbar(im, ax=ax)
            fig.savefig(out / f"{test}_grid.png")
            plt.close(fig)
            lines.extend(["", f"![Grid]({test}_grid.png)"])
    (out / "report.md").write_text("\n".join(lines) + "\n", encoding="utf8")


K = (0.4, 0.8, 1.6, 3.2, 6.4, 12.8)
B = (0.01, 0.02, 0.04, 0.08)


def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.ArgumentDefaultsHelpFormatter
    )
    p.add_argument("--test", choices=(*TESTS, "sweep"), required=True)
    p.add_argument("--sweep-test", choices=(*TESTS, "all"), default="all")
    for name, default, help_text in [
        ("duration", 4.0, "seconds"),
        ("trials", 1, "paired trials per scenario"),
        ("workers", 1, "CPU processes"),
        ("seed", 42, "random seed"),
        ("push", 12.0, "nominal force N"),
        ("jitter", 0.002, "initial speed standard deviation m/s"),
        ("stiffness", 0.8, "Nm/rad outside sweep"),
        ("damping", 0.04, "Nm s/rad outside sweep"),
        ("resistance", 0.1, "assumed effective motor ohms"),
        ("kt", 0.106, "assumed motor Nm/A"),
        ("efficiency", 0.9, "assumed transmission efficiency"),
    ]:
        p.add_argument("--" + name, type=type(default), default=default, help=help_text)
    p.add_argument("--out", type=Path, help="new output directory")
    p.add_argument(
        "--all-traces",
        action="store_true",
        help="save every trial instead of trial zero only",
    )
    args = p.parse_args()
    for key, value in vars(args).items():
        if type(value) in (int, float) and (
            not math.isfinite(value)
            or value < 0
            or (value == 0 and key not in ("seed", "jitter", "damping"))
        ):
            p.error(f"Invalid {key}")
    sweep = args.test == "sweep"
    tests = (
        TESTS
        if sweep and args.sweep_test == "all"
        else [args.sweep_test if sweep else args.test]
    )
    if args.efficiency > 1 or args.duration < max(
        dict(standing=0.01, push=1.2, shift=1.5, transition=2.75)[t] for t in tests
    ):
        p.error(
            "Efficiency must be <=1 and duration must cover the scenario (use 4 s or more)"
        )
    if args.out is None:
        from datetime import datetime

        args.out = Path("results/passive_toe") / (
            args.test + "_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        )
    args.out.mkdir(parents=True, exist_ok=False)
    (args.out / "config.json").write_text(json.dumps(vars(args), default=str, indent=2))
    params = [(0.0, 0.0)] + (
        list(itertools.product(K, B)) if sweep else [(args.stiffness, args.damping)]
    )
    jobs = [
        (args, t, i, k, b) for t in tests for k, b in params for i in range(args.trials)
    ]
    print(f"{len(jobs)} simulations in {args.out}", flush=True)
    results = []
    with ProcessPoolExecutor(args.workers) as pool:
        for r in pool.map(trial, jobs):
            results.append(r)
            print(
                f'{len(results)}/{len(jobs)} {r["test"]} {r["model"]} fall={r["fall"]} hold={r["hold_s"]:.3f}s',
                flush=True,
            )
    save_csv(args.out / "trials.csv", results)
    report(args, results)
    print(args.out / "report.md")


if __name__ == "__main__":
    main()
