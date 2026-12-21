# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["ngsolve==6.2.2608", "numpy>=2,<3"]
# ///
"""Rev F radial assembly screen. Run with uv run cad/source/knee_assembly.py."""

import argparse
import json
from math import pi
from pathlib import Path

import netgen.occ as occ
import ngsolve as ng
import numpy as np

from knee_baseline import E, NU, REV_F, chassis, elasticity, mesh_chassis


ASSEMBLY = Path(__file__).resolve().parents[1] / "assemblies/DB-KNE-001_F.step"
ROOT, ROPE, TIP = 33.5, 51.1, 72.2  # flange top, mid-drum, journal center, mm
BEARINGS = (38., 64.2)


def braced_mesh(h):
    parts = occ.OCCGeometry(str(ASSEMBLY)).shape.solids
    base, = [b for b in parts if abs(b.mass - 132817.82) < .1]
    brace, = [b for b in parts if abs(b.mass - 28700.70) < .1]
    # Remove the 0.2 mm radial ledge at each bolt hole in the analysis
    # geometry. Fuse only the clamped face; no bonded steel shank.
    for x, y in [(15.1, 0), (-15.1, 0), (0, 15.1), (0, -15.1)]:
        brace = brace - occ.Cylinder(occ.Pnt(77.125+x, y, 68), occ.Z, 2.2, 12)
    joined = base + brace
    if len(joined.solids) != 1 or abs(joined.mass - 161412.97) > .1:
        raise ValueError("Rev F brace-to-spindle union failed")
    return mesh_chassis(joined, h, braced=True)


def flexibility(mesh, braced):
    """FE flexibility between axis pairs at the rope and journal planes."""
    V, K = elasticity(mesh)
    v = V.TestFunction()

    def integral(face, f):
        return ng.Integrate(f, mesh, definedon=mesh.Boundaries(face), order=8)

    def unit(face, weight=1.):
        return weight / integral(face, weight)

    # Smooth contact bands on the unpartitioned cylindrical surface.
    # Sigma gives the same variance as a uniform 6 mm axial band.
    bands = [unit("hub", ng.exp(-(ng.z-z)**2/6)) for z in BEARINGS]
    z0, z1 = [integral("hub", w*ng.z) for w in bands]
    if max(abs(z0-38), abs(z1-64.2)) > .3:
        raise ValueError("Bearing load center outside tolerance")
    share = (ROPE-z0)/(z1-z0)
    seats = [("hub", (1-share)*bands[0]+share*bands[1])]
    if braced:
        seats.append(("journal", unit("journal")))

    # One unit closing force per plane. A rigid motor transfers the force
    # and its moment to the two bolt rows without fixing their rotation.
    left, right = unit("left"), unit("right")
    span = integral("right", right*ng.x) - integral("left", left*ng.x)
    zm = (integral("right", right*ng.z) + integral("left", left*ng.z))/2
    loads = []
    for face, weight in seats:
        arm = integral(face, weight*ng.z) - zm
        f = ng.LinearForm(V)
        f += -weight*v[0]*ng.ds(face)
        f += left*(.5*v[0]+arm/span*v[2])*ng.ds("left")
        f += right*(.5*v[0]-arm/span*v[2])*ng.ds("right")
        f.Assemble()
        loads.append(f)

    inv = K.mat.Inverse(V.FreeDofs(), inverse="sparsecholesky")
    free = ng.Projector(V.FreeDofs(), True)
    C = np.empty((len(loads), len(loads)))
    seat_motion = np.zeros(len(loads))
    if braced:
        # Sample an equally high 7 mm band inside the output-side bore.
        band = unit("passage", ng.IfPos(3.5**2-(ng.z-TIP)**2, 1., 0.))
        if abs(integral("passage", band*ng.z) - TIP) > .1:
            raise ValueError("Brace output observation missed the journal plane")
    residuals = []
    for j, f in enumerate(loads):
        field = ng.GridFunction(V)
        u = field.vec
        u.data = inv * f.vec
        if braced:
            seat_motion[j] = (integral("journal", field[0]*unit("journal"))
                              - integral("passage", field[0]*band))
        r = f.vec.CreateVector()
        r.data = K.mat*u - f.vec
        r.data = free*r
        residuals.append(ng.Norm(r)/ng.Norm(f.vec))
        for i, g in enumerate(loads):
            C[i, j] = ng.InnerProduct(g.vec, u)
    if (max(residuals) > 1e-6 or not np.allclose(C, C.T, atol=1e-10)
            or np.linalg.eigvalsh(C).min() <= 0):
        raise ValueError("Equilibrium, reciprocity or energy check failed")
    return C, seat_motion, max(residuals)


def shaft(reinforced):
    """Cantilever flexibility, bending plus shear. The two transverse
    screws at x=±5 contribute the parallel-axis terms in this plane."""
    area = pi*(7**2-4*1.5**2)
    inertia = pi/4*(7**4-4*1.5**4) - 2*pi*1.5**2*5**2
    ei = E*inertia
    ga = E/(2*(1+NU))*area
    if reinforced:
        # Optimistic full strain transfer to nominal 2.4 mm thread cores.
        r = 1.2
        ei += 200000*(pi*r**4 + 2*pi*r**2*5**2)
        ga += 200000/(2*1.3)*4*pi*r**2
    a = np.array([ROPE-ROOT, TIP-ROOT])
    m = np.minimum.outer(a, a)
    return m**2*(3*np.maximum.outer(a, a)-m)/(6*ei) + m/(.9*ga)


def response(C, seat_motion, load, reinforced, joint_compliance=0.):
    # Enforce journal compatibility via a single radial reaction. No
    # moment or spin restraint is applied across the rotating bearing.
    B = shaft(reinforced)
    total = C + B[:len(C), :len(C)]
    reaction = 0.
    brace_closure = None
    if len(C) == 2:
        reaction = load*total[1, 0]/(total[1, 1]+joint_compliance)
        closure, journal = total @ [load, -reaction]
        brace_closure = float(seat_motion @ [load, -reaction])
        if abs(journal-reaction*joint_compliance) > 1e-8:
            raise ValueError("Bearing compatibility failed")
    else:
        closure = total[0, 0]*load
    return dict(closure_mm=float(closure), brace_seat_closure_mm=brace_closure,
                stiffness_N_per_mm=float(load/closure),
                brace_reaction_N=float(reaction))


def study(h, braced, load):
    mesh = braced_mesh(h) if braced else chassis(h, REV_F)
    C, seat_motion, residual = flexibility(mesh, braced)
    cases = {"no_steel_credit": response(C, seat_motion, load, False),
             "coupled_cores": response(C, seat_motion, load, True)}
    if braced:
        for k in (1000, 250):
            cases[f"coupled_extra_{k}_N_per_mm"] = response(C, seat_motion, load, True, 1/k)
    return dict(braced=braced, load_N=load, maxh_mm=h, elements=mesh.ne,
                residual=residual, flexibility_mm_per_N=C.tolist(), cases=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sizes", type=float, nargs="+", default=[3., 2.5])
    parser.add_argument("--load", type=float, default=100.)
    args = parser.parse_args()
    if args.load <= 0 or min(args.sizes) <= 0:
        parser.error("Load and element sizes must be positive")
    ng.SetNumThreads(4)
    with ng.TaskManager():
        for h in args.sizes:
            for braced in (False, True):
                print(json.dumps(study(h, braced, args.load)), flush=True)
