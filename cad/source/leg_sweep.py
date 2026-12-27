# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["coal==3.0.3", "numpy"]
# ///
"""Screen a SolidCraft rest snapshot against leg_motion.py studies, in mm."""
import json
import sys
import subprocess
from itertools import combinations

import numpy as np


PIVOTS = np.array([[0, 0, 80], [0, 0, 40], [0, 0, 0],
                   [-69.7320131872, 0, -149.540784861],
                   [-27.0268707453, 0, -308.918546199],
                   [32.9731292547, 0, -372.918546199]])
PREFIX = ["", "Roll ", "Pitch ", "Knee ", "Ankle "]


def link(name):
    if name in ("Passive toe", "Toe pin"):
        return 6 if name == "Passive toe" else 5
    i = max(k for k, p in enumerate(PREFIX) if name.startswith(p))
    return i + (name[len(PREFIX[i]):] in ("Output", "Slider A", "Slider B", "Screw A", "Screw B"))


def transforms(q):
    frames = [(np.eye(3), np.zeros(3))]
    for p, axis, angle in zip(PIVOTS, [2, 0, 1, 1, 1, 1], np.radians(q), strict=True):
        c, s = np.cos(angle), np.sin(angle)
        rot = np.roll(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]),
                      (axis-2, axis-2), axis=(0, 1))
        r, t = frames[-1]
        frames.append((r @ rot, t + r @ (p - rot @ p)))
    return frames


def mesh(b):
    import coal

    m = coal.BVHModelOBBRSS()
    vertices = coal.StdVec_Vec3s()
    triangles = coal.StdVec_Triangle()
    for v in np.asarray(b["positions"]):
        vertices.append(v)
    for face in b["faces"]:
        for tri in face["triangles"]:
            triangles.append(coal.Triangle(*tri))
    m.beginModel(len(triangles), len(vertices))
    m.addSubModel(vertices, triangles)
    m.endModel()
    return m


def run(snapshot, path):
    import coal

    with open(snapshot) as f:
        bodies = json.load(f)["bodies"]
    names = [b["name"] for b in bodies]
    groups = np.array(list(map(link, names)))
    assert np.bincount(groups).tolist() == [37, 41, 41, 41, 41, 6, 1]
    # Only the 10 coaxial, zero-gap race OD / housing interfaces.
    seats = {frozenset((p+"Output", p+side)) for p in PREFIX for side in ("Inboard", "Outboard")}
    pairs = [(i, j) for i, j in combinations(range(len(names)), 2)
             if groups[i] != groups[j] and frozenset((names[i], names[j])) not in seats]
    a, b = np.array(pairs).T
    lo = np.array([np.min(o["positions"], axis=0) for o in bodies])
    hi = np.array([np.max(o["positions"], axis=0) for o in bodies])
    center, half = (hi+lo)/2, (hi-lo)/2
    models = {}
    if path.endswith(".sc"):
        data = subprocess.check_output(["solidcraft-cli", "exec", "--in", path, "motion.list", "{}"])
        studies = [dict(params=s) for s in json.loads(data)["studies"]]
    else:
        with open(path) as f:
            studies = json.load(f)
    request = coal.CollisionRequest()
    margin = 2.
    request.security_margin = margin
    cache = {}
    for study in studies:
        spec = study["params"]
        samples = np.arange(spec["steps"]+1)
        angles = np.array([np.interp(samples, *np.array(k["points"]).T) for k in spec["keys"]]).T
        hits, gap, review = {}, (margin,), {}
        for n, q in enumerate(angles):
            frames = transforms(q)
            tf = [coal.Transform3s(r, t) for r, t in frames]
            R, T = map(np.array, zip(*frames))
            mid = np.einsum("ijk,ik->ij", R[groups], center) + T[groups]
            ext = np.einsum("ijk,ik->ij", np.abs(R[groups]), half)
            l, h = mid-ext, mid+ext
            near = np.all((l[a] <= h[b]+margin) & (l[b] <= h[a]+margin), axis=1)
            for k in np.flatnonzero(near):
                i, j = pairs[k]
                for idx in (i, j):
                    if idx not in models:
                        models[idx] = mesh(bodies[idx])
                g, f = sorted((groups[i], groups[j]))
                key = (k, *q[g:f])
                if key not in cache:
                    args = models[i], tf[groups[i]], models[j], tf[groups[j]]
                    cache[key] = (coal.distance(*args, coal.DistanceRequest(), coal.DistanceResult())
                                  if coal.collide(*args, request, coal.CollisionResult()) else np.inf)
                dist = cache[key]
                if dist <= 1e-6:
                    hits.setdefault((names[i], names[j]), []).append(n)
                else:
                    # Two surfaces at 0.035 mm chord tolerance can hide shallow overlaps.
                    if dist <= .07:
                        review.setdefault((names[i], names[j]), []).append(n)
                    if dist < gap[0] and f != 6:
                        gap = (dist, names[i], names[j], n)
        print(spec["name"], len(angles), "nearest positive excluding toe under 2:", gap, flush=True)
        for pair, steps in review.items():
            print("verify with exact solids:", pair, "steps", steps)
        if spec["name"].startswith("Sweep"):
            col = np.argmax(np.ptp(angles, axis=0))
            blocked = {n for steps in hits.values() for n in steps}
            zero = np.argmin(abs(angles[:, col]))
            for direction in (-1, 1):
                for i in range(zero, -1 if direction < 0 else len(angles), direction):
                    if i in blocked:
                        print("first contact", angles[i, col], [p for p, steps in hits.items() if i in steps])
                        break
        else:
            for pair, steps in hits.items():
                print(pair, len(steps), steps[:4], steps[-4:], flush=True)


if __name__ == "__main__":
    run(*sys.argv[1:])
