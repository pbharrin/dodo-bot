# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["ngsolve==6.2.2608", "numpy>=2,<3"]
# ///
"""Static closing-load baseline. Run: uv run cad/source/knee_baseline.py --revision F"""

import argparse
import json
from pathlib import Path
import subprocess
import tempfile

import netgen.occ as occ
import ngsolve as ng
import numpy as np


STEP = Path(__file__).resolve().parents[1] / "step/DB-KNE-001_D_chassis_prototype.step"
REV_F = STEP.with_name("DB-KNE-001_F_chassis_prototype.step")
E, NU = 2100., .38  # T01 solid PETG, N and mm
FORCE = 100.


def export_blank(cli, path):
    steps = [
        {"command": "timeline.suppress",
         "params": {"feature": "Six driver side pockets", "suppressed": True}},
        {"command": "file.export", "params": {"path": str(path), "bodies": ["Chassis"]}},
    ]
    source = STEP.parents[1] / "source/DB-KNE-001_D.sc"
    subprocess.run([cli, "run", "-", "--in", str(source), "--quiet"],
                   input=json.dumps(steps), text=True, check=True)


def chassis(h, step):
    shape = occ.OCCGeometry(str(step)).shape
    expected_volume = {STEP: 140832.59, REV_F: 132817.82}.get(step, 150496.84)
    if len(shape.solids) != 1 or abs(shape.mass - expected_volume) > .1:
        raise ValueError(f"Unexpected chassis volume: {step}")
    return mesh_chassis(shape, h)


def mesh_chassis(shape, h, braced=False):
    def tag(name, center, area):
        face, = [f for f in shape.faces if abs(f.mass - area) < .01
                 and np.linalg.norm(np.array(tuple(f.center)) - center) < .001]
        face.name = name

    for x in (-31, 31):
        for y in (-44, 44):
            tag("pad", (x, y, -10), np.pi * (7**2 - 2.25**2))
    tag("hub", (77.125, 0, 51.85), np.pi * 40 * 33.7)
    if braced:
        tag("journal", (0, 0, 72.2), np.pi * 28 * 7)
        tag("passage", (77.125, 0, 35.35), np.pi * 20.2 * 86.7)
    for sign in (-1, 1):
        for side in (-1, 1):
            tag("left" if sign < 0 else "right",
                (sign * np.sqrt(200), side * np.sqrt(200), -1.8), np.pi * 4.5 * 3.6)
    mesh = ng.Mesh(occ.OCCGeometry(shape).GenerateMesh(
        maxh=h, grading=.45, curvaturesafety=1.1, segmentsperedge=.4))
    mesh.Curve(2)
    if abs(ng.Integrate(1, mesh) / shape.mass - 1) > .001:
        raise ValueError("Mesh volume differs from CAD by more than 0.1%")
    return mesh


def elasticity(mesh):
    V = ng.VectorH1(mesh, order=2, dirichlet="pad")
    u, v = V.TnT()
    mu = E / (2 * (1 + NU))
    lam = E * NU / ((1 + NU) * (1 - 2 * NU))
    K = ng.BilinearForm(V, symmetric=True)
    K += (2 * mu * ng.InnerProduct(ng.Sym(ng.Grad(u)), ng.Sym(ng.Grad(v)))
          + lam * ng.div(u) * ng.div(v)) * ng.dx

    K.Assemble()
    return V, K


def solve(h, step):
    mesh = chassis(h, step)
    V, K = elasticity(mesh)
    v = V.TestFunction()

    def integral(name, field):
        return ng.Integrate(field, mesh, definedon=mesh.Boundaries(name))

    area = {n: integral(n, 1) for n in ("pad", "hub", "left", "right")}
    if not np.allclose(list(area.values()), [552.135, 4234.867, 101.788, 101.788], rtol=.005):
        raise ValueError(f"Check loaded and supported areas: {area}")

    # Apply uniform tractions to the same surfaces as T01. Use meshed
    # centroids so the opposing X resultants balance about Y exactly.
    def mean(name, field):
        return integral(name, field) / area[name]

    span = mean("right", ng.x) - mean("left", ng.x)
    lever = mean("hub", ng.z) - (mean("left", ng.z) + mean("right", ng.z)) / 2
    force = ng.LinearForm(V)
    for face, fx, fz in [("hub", -FORCE, 0), ("left", FORCE/2, FORCE*lever/span),
                         ("right", FORCE/2, -FORCE*lever/span)]:
        force += ((fx*v[0] + fz*v[2]) / area[face]) * ng.ds(face)
    force.Assemble()
    displacement = ng.GridFunction(V)
    displacement.vec.data = K.mat.Inverse(V.FreeDofs(), inverse="sparsecholesky") * force.vec

    # Extrapolate the small motor mount rotation to the spindle load plane.
    # The volume-average motion of the whole plate is not the axis motion.
    dx = displacement[0]
    tilt = (mean("left", displacement[2]) - mean("right", displacement[2])) / span
    motor = (mean("left", dx) + mean("right", dx)) / 2 + tilt * lever
    hub = mean("hub", dx)
    # Slope of the fitted spindle centerline over the bearing support.
    z = ng.z - mean("hub", ng.z)
    hub_tilt = mean("hub", z * dx) / mean("hub", z*z)
    closure = motor - hub
    work = ng.InnerProduct(force.vec, displacement.vec)
    residual = force.vec.CreateVector()
    residual.data = K.mat * displacement.vec - force.vec
    residual.data = ng.Projector(V.FreeDofs(), True) * residual
    rel = ng.Norm(residual) / ng.Norm(force.vec)
    if rel > 1e-6 or closure <= 0 or not np.isclose(work, FORCE * closure, rtol=1e-4):
        raise ValueError(f"Equilibrium or work check failed: {rel=}, {work=}, {closure=}")
    motion = np.array([c.vec.FV().NumPy()[:mesh.nv] for c in displacement.components])
    magnitude = np.linalg.norm(motion, axis=0)
    return dict(model={STEP: "Rev D", REV_F: "Rev F"}.get(step, "blank"), load_N=FORCE,
                max_element_mm=h, tetrahedra=mesh.ne, dofs=V.ndof, residual=rel,
                peak_vertex_mm=float(magnitude.max()), hub_x_mm=hub, motor_x_mm=motor,
                relative_pitch_deg=float(np.degrees(tilt - hub_tilt)), closure_mm=closure,
                stiffness_N_per_mm=FORCE/closure, compliance_N_mm=work)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--revision", choices=["D", "F"], default="D")
    parser.add_argument("--sizes", nargs="+", type=float, default=[3., 2.5])
    parser.add_argument("--compare-blank", action="store_true", help="Also suppress Rev D's pockets")
    parser.add_argument("--cli", default="/Applications/SolidCraft.app/Contents/MacOS/solidcraft-cli")
    args = parser.parse_args()
    if args.compare_blank and args.revision != "D":
        parser.error("--compare-blank uses Rev D only")
    ng.SetNumThreads(4)
    with ng.TaskManager(), tempfile.TemporaryDirectory() as tmp:
        inputs = [REV_F if args.revision == "F" else STEP]
        if args.compare_blank:
            blank = Path(tmp) / "blank.step"
            export_blank(args.cli, blank)
            inputs.append(blank)
        for step in inputs:
            for size in args.sizes:
                print(json.dumps(solve(size, step), indent=2), flush=True)
