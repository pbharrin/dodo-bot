# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["coal==3.0.3", "numpy"]
# ///
"""Bilateral clearance check. Inputs: rest snapshot JSON, DB-BOT-001_A.sc."""
from itertools import combinations
import json
import subprocess
import sys

import coal
import numpy as np

from leg_sweep import PREFIX, link, mesh, transforms


def frames(q):
    # Right joint axes point in the same world directions as left at rest.
    # The snapshot already has right-handed world coordinates on both sides.
    delta = np.array([0., -200., 0.])
    return transforms(q[:6]) + [(r, t + delta - r @ delta) for r, t in transforms(q[6:])]


def run(snapshot, design):
    with open(snapshot) as stream:
        bodies = json.load(stream)["bodies"]
    names = [o["name"] for o in bodies]
    right = {n for n in names if n.endswith(" (2)")}
    left = {n[:-4] for n in right}
    assert len(left) == 208 and left.issubset(names)
    group = np.array([link(n) if n in left else 7+link(n[:-4]) if n in right else 0
                      for n in names])
    side = np.array([0 if n in left else 1 if n in right else 2 for n in names])
    seats = {frozenset((p+"Output"+suffix, p+race+suffix))
             for p in PREFIX for race in ("Inboard", "Outboard") for suffix in ("", " (2)")}
    pairs = [(i, j) for i, j in combinations(range(len(names)), 2)
             if group[i] != group[j] and {group[i], group[j]} != {0, 7}
             and frozenset((names[i], names[j])) not in seats]
    ia, ib = np.array(pairs).T
    category = np.where(side[ia] == side[ib], 0, np.maximum(side[ia], side[ib]))
    low = np.array([np.min(o["positions"], axis=0) for o in bodies])
    high = np.array([np.max(o["positions"], axis=0) for o in bodies])
    center, half = (low+high)/2, (high-low)/2
    models = {}
    data = subprocess.check_output(["solidcraft-cli", "exec", "--in", design, "motion.list", "{}"])
    for study in json.loads(data)["studies"]:
        if len(study["keys"]) != 12:
            continue
        keys = {k["joint_name"]: k["points"] for k in study["keys"]}
        steps = np.arange(study["steps"]+1)
        q = np.array([np.interp(steps, *np.array(keys[p+j]).T) for p in ("", "Right ")
                      for j in ("Hip yaw", "Hip roll", "Hip pitch", "Knee pitch", "Ankle pitch", "Toe pitch")]).T
        best = [(np.inf,)]*3
        hits = {}
        for n, pose in enumerate(q):
            f = frames(pose)
            tf = [coal.Transform3s(r, t) for r, t in f]
            r, t = map(np.array, zip(*f))
            mid = np.einsum("ijk,ik->ij", r[group], center) + t[group]
            ext = np.einsum("ijk,ik->ij", abs(r[group]), half)
            # Conservative world boxes. Prune only beyond a known smaller
            # clearance for this class; keep checking every potential clash.
            gap = np.max(abs(mid[ia]-mid[ib])-ext[ia]-ext[ib], axis=1)
            for k in np.flatnonzero(gap <= np.maximum(.07, [x[0] for x in best])[category]):
                c = category[k]
                if gap[k] > max(.07, best[c][0]):
                    continue
                i, j = pairs[k]
                for idx in i, j:
                    if idx not in models:
                        models[idx] = mesh(bodies[idx])
                d = coal.distance(models[i], tf[group[i]], models[j], tf[group[j]],
                                  coal.DistanceRequest(), coal.DistanceResult())
                if d <= .07:
                    hits.setdefault((names[i], names[j]), []).append(n)
                if d < best[c][0]:
                    best[c] = d, n, names[i], names[j]
        print(study["name"], len(q), "within leg / between legs / torso", best,
              "check exactly", hits, flush=True)


if __name__ == "__main__":
    run(*sys.argv[1:])
