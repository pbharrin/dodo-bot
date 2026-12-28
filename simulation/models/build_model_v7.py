# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["mujoco==3.17.0", "numpy", "trimesh==5.2.6", "scipy", "fast-simplification"]
# ///
"""Build the mechanical Dodo v7 model: uv run simulation/models/build_model_v7.py"""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
CAD = HERE.parents[1] / "cad/source"
sys.path.insert(0, str(CAD))
from leg_sweep import PREFIX, PIVOTS, link, transforms
from robot_mass import PRINTS

DESIGN = CAD / "DB-BOT-001_A.sc"
SIDES = ("left", "right")
LINKS = ("hip_yaw", "hip_roll", "thigh", "shank", "foot", "toe")
JOINTS = ("Hip yaw", "Hip roll", "Hip pitch", "Knee pitch", "Ankle pitch", "Toe pitch")
# robot_mass.py: total grams per part family, in PRINTS order, rounded to 0.1 g.
SLICES = {
    "light": [129.6, 23, 96.8, 151.1, 23.4, 23.4, 241, 252.1, 235.4, 231.8, 177.2, 35.6, 153.6, 138.1],
    "heavy": [194.8, 29.1, 136.5, 220.4, 32.1, 32, 373.5, 388.9, 359, 354.8, 268, 52.3, 220.5, 181.7],
}
COLORS = {"structure": ".18 .46 .60 1", "metal": ".61 .66 .69 1",
          "drive": ".16 .19 .22 1", "electronics": ".16 .35 .24 1",
          "cover": ".78 .86 .9 .52", "accent": ".94 .52 .14 1"}


def extract():
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "rest.json"
        subprocess.run(["solidcraft-cli", "export-snapshot", DESIGN, "--out", path,
                        "--tolerance", "0.15"], check=True)
        snap = json.loads(path.read_bytes())
    assert snap["unit"] == "mm" and not snap["failures"]
    assembly = json.loads(subprocess.check_output(
        ["solidcraft-cli", "exec", "--in", DESIGN, "joint.list", "{}"]))
    assert not assembly["errors"] and not assembly["conflicts"]
    joints = {j["name"]: j for j in assembly["joints"] if not j["suppressed"]}
    assert len(joints) == 12
    meshes = {}
    for b in snap["bodies"]:
        m = trimesh.Trimesh(b["positions"], [tri for f in b["faces"] for tri in f["triangles"]])
        assert m.is_volume, b["name"]
        meshes[b["name"]] = m
    assert len(meshes) == 429
    evaluated = json.loads(subprocess.check_output(["solidcraft-cli", "eval", DESIGN]))
    volumes = {b["name"]: b["volume_mm3"] for b in evaluated["bodies"]}
    assert volumes.keys() == meshes.keys()
    return meshes, joints, volumes


def allocate(meshes, volumes, profile, battery):
    """Distribute measured sets over CAD volumes; assign each allowance once."""
    inputs = json.loads((CAD / "actuator_assumptions.json").read_text())
    bench = inputs["bench_mass_g"]
    totals = np.array(SLICES["heavy" if profile == "heavy" else "light"])
    print_g = dict(zip(PRINTS, totals * ({"light": 1912, "heavy": 2843.6,
                                         "target": 2000}[profile] / totals.sum()), strict=True))
    counts = Counter()
    parts = defaultdict(list)
    paired = {n.removesuffix(" (2)") for n in meshes if n.endswith(" (2)")}
    assert len(paired) == 208
    for name, mesh in meshes.items():
        n = name.removesuffix(" (2)")
        side = "left" if n == name else "right"
        idx = link(n) if n in paired else 0
        body = side + "_" + LINKS[idx-1] if idx else "torso"
        prefix = max((p for p in PREFIX if n.startswith(p)), key=len)
        part = n.removeprefix(prefix)
        family = n if n in PRINTS else part
        color = "metal"
        if family in PRINTS:
            counts[family] += 1
            g = print_g[family] / PRINTS[family]
            color = "cover" if n == "Vented cowl" else "structure"
            if part.startswith("Slider"):
                g += bench["four_bearings_3x10x4"] / 2
            if part == "Output":
                color = "accent"
        elif part == "LA8308":
            g, color = inputs["motor"]["mass_g"]["value"], "drive"
        elif part in ("XDrive", "AS5047P", "Sink", "MKDS5"):
            suffix = name[len(n):]
            volume = sum(meshes[prefix + k + suffix].volume
                         for k in ("XDrive", "AS5047P", "Sink", "MKDS5"))
            g = inputs["driver"]["mass_g_with_4_M3x20_screws"]["value"] * mesh.volume / volume
            color = "electronics"
        elif part == "Magnet":
            g = 6  # lump cord, inserts and magnet
        elif part in ("Inboard", "Outboard"):
            g = bench["bearing_40x50x6"]
        elif part == "Input bearing":
            g = bench["bearing_15x28x7"]
        elif part.startswith(("Brace M4", "Locknut")):
            bolt = part.startswith("Brace")
            g = bench["four_m4x70_with_locknuts"] / 4 * (.84 if bolt else .16)
            if bolt and not prefix:
                g += 10 * np.pi * 2**2 * .00785
        elif part.startswith(("Stator M4", "Stator washer")):
            g = bench["four_m4x12_with_washers"] / 4 * (.86 if "M4" in part else .14)
        elif part.startswith("Rotor CS"):
            g = bench["four_rotor_screws"] / 4
        elif part.startswith("Drum M3"):
            g = bench["four_m3x45"] / 4
        elif part.startswith(("Screw ", "Toe pin", "Lid M3")):
            g = volumes[name] * .00785
        elif n == "Battery envelope":
            g, color = battery, "drive"
        elif n.startswith("Pack band"):
            g, color = 125, "drive"  # symmetric torso harness allowance
        elif n in ("Controller", "Power distribution"):
            g, color = 90, "electronics"
        elif n.endswith(" keepout"):
            continue
        else:
            raise ValueError(name)
        parts[body].append((name, mesh, float(g), color))
    assert counts == PRINTS
    for side in SIDES:
        for label, grams, length in (("foot", 35, 104), ("toe", 15, 44)):
            group = parts[side+"_"+label]
            base = next(m for n, m, _, _ in group if n.startswith(("Ankle Output", "Passive toe")))
            bottom = base.vertices[base.vertices[:, 2] < base.bounds[0, 2]+.01]
            center = (bottom.min(0) + bottom.max(0)) / 2
            pad = trimesh.creation.box([length, 80, 3])
            pad.apply_translation(center + [0, 0, 1.5])
            group.append(("Sole allowance", pad, grams, None))
    return parts


def inertial(group, origin):
    mass = np.array([g for _, _, g, _ in group]) / 1000
    points = np.array([m.center_mass for _, m, _, _ in group])
    center = np.average(points, weights=mass, axis=0)
    tensor = np.zeros((3, 3))
    for kg, (_, mesh, _, _), d in zip(mass, group, points-center):
        tensor += kg * (mesh.moment_inertia / mesh.volume + np.eye(3)*(d@d) - np.outer(d, d))
    tensor *= 1e-6
    assert np.linalg.eigvalsh(tensor).min() > 0
    return dict(mass_kg=float(mass.sum()), com_local_m=((center-origin)/1000).tolist(),
                inertia_com_kg_m2=tensor.tolist(),
                components_g={n: round(g, 5) for n, _, g, _ in group})


def drive_parameters(parts, meshes, inputs):
    """Spin about the yaw input shaft; all ten cartridges share this hardware."""
    spinning = [row for row in parts["torso"] if row[0] == "Input" or
                row[0].startswith(("Drum M3", "Rotor CS")) and not row[0].endswith(" (2)")]
    assert len(spinning) == 9
    props = inertial(spinning, meshes["Input bearing"].center_mass)
    x, y, _ = props["com_local_m"]
    drum = props["inertia_com_kg_m2"][2][2] + props["mass_kg"] * (x*x + y*y)
    motor = inputs["motor"]["v7_dynamics"]
    ratio = inputs["capstan"]["ratio"]["rope_centreline_estimate"]
    rotor = motor["bare_rotor_inertia_kg_m2"]
    return dict(ratio=ratio, rotor_kg_m2=rotor, input_kg_m2=drum,
                input_mass_kg=props["mass_kg"], armature_kg_m2=(rotor+drum)*ratio**2,
                kt_Nm_per_A=motor["kt_odrive_q_axis_Nm_per_A"],
                phase_ohm=motor["winding_resistance"]["line_to_line_ohm"]/2,
                current_A=motor["reported_continuous"]["current_A"],
                bus_V=22.2, efficiency=.85, torque_Nm=10., damping=.05, friction=.05,
                toe_stiffness=.35, toe_damping=.025)


def vec(values):
    return " ".join(f"{v:.11g}" for v in values)


def geometry(asset, node, group, origin, folder, meshes):
    name = node.get("name")
    visuals = defaultdict(list)
    mask = {"left": ("2", "5"), "right": ("4", "3"), "torso": ("8", "1")}[name.split("_")[0]]
    contact = dict(contype=mask[0], conaffinity=mask[1], group="3", rgba="0 0 0 0")
    for n, mesh, _, color in group:
        if color:
            render = mesh
            if len(mesh.faces) > 600:
                render = mesh.simplify_quadric_decimation(face_count=max(600, len(mesh.faces)//5))
            visuals[color].append(render)
        center = mesh.bounds.mean(0)
        if n == "Sole allowance":
            center[2] += 4.5
            size = [mesh.extents[0]/2, 40, 6]
            ET.SubElement(node, "geom", name=name, type="box", size=vec(np.array(size)/1000),
                          pos=vec((center-origin)/1000), friction="1 .02 .01", margin="1e-7", **contact)
            ET.SubElement(node, "site", name=name, size=".003",
                          pos=vec((center-origin-[0, 0, 6])/1000))
        elif "LA8308" in n:
            axis = np.eye(3)[mesh.extents.argmin()]
            ET.SubElement(node, "geom", type="cylinder", size=vec([.046265, mesh.extents.min()/2000]),
                          pos=vec((center-origin)/1000), zaxis=vec(axis), **contact)
        elif "MKDS5" in n or n in ("Pelvis deck", "Vented cowl"):
            ET.SubElement(node, "geom", type="box", size=vec(mesh.extents/2000),
                          pos=vec((center-origin)/1000), **contact)
        elif n.removesuffix(" (2)").endswith("Output"):
            # Output drum proxy centered between the two bearing seats.
            axis = {"hip_yaw": 2, "hip_roll": 0}.get(name.split("_", 1)[1], 1)
            offset = origin.copy()
            prefix = n.split("Output")[0]
            suffix = " (2)" if n.endswith(" (2)") else ""
            offset[axis] = np.mean([meshes[prefix+k+suffix].center_mass[axis]
                                    for k in ("Inboard", "Outboard")])
            ET.SubElement(node, "geom", type="cylinder", size=".068 .0161",
                          pos=vec((offset-origin)/1000), zaxis=vec(np.eye(3)[axis]), **contact)
    for color, chunks in visuals.items():
        key = name+"_"+color
        merged = trimesh.util.concatenate(chunks)
        merged.apply_translation(-origin)
        merged.apply_scale(.001)
        merged.export(folder / (key+".stl"))
        ET.SubElement(asset, "mesh", name=key, file=key+".stl")
        ET.SubElement(node, "geom", {"class": "visual"}, type="mesh", mesh=key, rgba=COLORS[color])


def check_kinematics(model, data, floor):
    """Cross-check against the independent CAD clearance sweep at asymmetric poses."""
    for side in SIDES:
        for label in ("foot", "toe"):
            assert data.sensor(f"{side}_{label}_floor_found").data[0] > 0
    for pose in ([12, -7, -18, 24, -9, -15], [-10, 9, 20, -12, 14, -5]):
        other = [-v for v in pose[:5]] + [-25]
        data.qpos[7:] = np.radians(pose + other)
        mj.mj_forward(model, data)
        for side, angles, y in zip(SIDES, (pose, other), (100, -100)):
            for label, pivot, (r, t) in zip(LINKS, PIVOTS, transforms(angles)[1:]):
                body = data.body(side+"_"+label)
                np.testing.assert_allclose(body.xpos, (r@pivot+t+[0, y, -floor])/1000, atol=1e-8)
                np.testing.assert_allclose(body.xmat.reshape(3, 3), r, atol=1e-8)


def build(out, profile, battery):
    meshes, joints, volumes = extract()
    parts = allocate(meshes, volumes, profile, battery)
    folder = out / "meshes/v7"
    folder.mkdir(parents=True, exist_ok=True)
    # Retain v6 world, IMU, camera, sensors and ten position-control channels.
    root = ET.parse(HERE / "dodo_v6.xml").getroot()
    root.set("model", "dodo_v7")
    root.find("compiler").set("meshdir", "meshes/v7")
    a = json.loads((CAD / "actuator_assumptions.json").read_text())
    drive = drive_parameters(parts, meshes, a)
    # Implicit damping is important for the low-inertia passive toes.
    option = root.find("option")
    option.remove(option.find("flag"))
    option.attrib.update(timestep=".002", integrator="implicitfast", iterations="50", ls_iterations="20")
    root.find("default/joint").attrib.update(armature=str(drive["armature_kg_m2"]),
        damping=str(drive["damping"]), frictionloss=str(drive["friction"]))
    root.find("default/position").set("forcerange", vec([-drive["torque_Nm"], drive["torque_Nm"]]))
    torso = root.find("worldbody/body")
    for child in torso.findall("geom") + torso.findall("body"):
        torso.remove(child)
    base = np.array([0., -100., 80.])
    floor = meshes["Passive toe"].bounds[0, 2]
    torso.set("pos", vec([0, 0, (base[2]-floor)/1000]))
    frames = {"torso": (torso, base)}
    for side in SIDES:
        parent, previous = torso, base
        for label, joint in zip(LINKS, JOINTS):
            data = joints[("Right " if side == "right" else "") + joint]
            angle = data["values"][0]
            assert data["type"] == "revolute" and angle["value"] == 0
            origin = np.array(data["frame_a"]["origin"])
            name = side+"_"+label
            node = ET.SubElement(parent, "body", name=name, pos=vec((origin-previous)/1000))
            limits = [-50, 35] if joint == "Hip pitch" else angle["limits"]
            passive = dict(armature="0", damping=str(drive["toe_damping"]),
                           stiffness=str(drive["toe_stiffness"]), frictionloss="0") if label == "toe" else {}
            ET.SubElement(node, "joint", name=side+"_"+joint.lower().replace(" ", "_"),
                          axis=vec(data["frame_a"]["z"]), range=vec(limits), **passive)
            frames[name] = node, origin
            parent, previous = node, origin
        ET.SubElement(root.find("sensor"), "contact", name=side+"_toe_floor_found",
                      geom1=side+"_toe", geom2="floor", num="1", reduce="mindist", data="found")
    manifest = dict(source=DESIGN.name, profile=profile, battery_g=battery, drive=drive, links={})
    for name, (node, origin) in frames.items():
        rec = inertial(parts[name], origin)
        rec["cad_origin_mm"] = origin.tolist()
        manifest["links"][name] = rec
        inertia = np.array(rec["inertia_com_kg_m2"])
        node.insert(0, ET.Element("inertial", mass=str(rec["mass_kg"]), pos=vec(rec["com_local_m"]),
                                  fullinertia=vec(inertia[[0,1,2,0,0,1],[0,1,2,1,2,2]])))
        geometry(root.find("asset"), node, parts[name], origin, folder, meshes)
    root.find("keyframe/key").set("qpos", torso.get("pos")+" 1 0 0 0"+" 0"*12)
    ET.indent(root)
    path = out / "dodo_v7.xml"
    ET.ElementTree(root).write(path)
    model = mj.MjModel.from_xml_path(str(path))
    d = mj.MjData(model)
    mj.mj_resetDataKeyframe(model, d, 0)
    mj.mj_forward(model, d)
    assert (model.nq, model.nv, model.nu) == (19, 18, 10)
    expected = (6041.9 + battery + {"target": 2000, "heavy": 2843.6, "light": 1912}[profile])/1000
    assert abs(model.body_mass.sum()-expected) < .0005, model.body_mass.sum()
    for name, (_, origin) in frames.items():
        np.testing.assert_allclose(d.body(name).xpos, (origin-[0,-100,floor])/1000, atol=1e-8)
    for side in SIDES:
        for label in ("foot", "toe"):
            assert abs(d.site(side+"_"+label).xpos[2]) < 1e-8
    assert not any(0 not in c.geom for c in d.contact)
    manifest.update(total_kg=float(model.body_mass.sum()), home_com_m=d.subtree_com[1].tolist())
    check_kinematics(model, d, floor)
    (out / "dodo_v7_manifest.json").write_text(json.dumps(manifest, indent=2)+"\n")
    print(path, manifest["total_kg"], "kg, CoM (m)", manifest["home_com_m"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=["target", "light", "heavy"], default="target")
    parser.add_argument("--battery-g", type=float, default=825, choices=range(750, 901), metavar="750..900")
    parser.add_argument("--out", type=Path, default=HERE)
    args = parser.parse_args()
    build(args.out, args.profile, args.battery_g)
