"""Generate stages, links and foot batches in order beside DB-KNE-001_F.sc."""
import json
from math import radians, sin, cos
from pathlib import Path
import sys

root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent
steps = []


def add(command, **params):
    steps.append(dict(command=command, params=params))


def write(name):
    (root / f"{name}.json").write_text(json.dumps(steps, indent=2))
    steps.clear()


a, b = sin(radians(25)), cos(radians(25))
c, d = sin(radians(15)), cos(radians(15))
for name, value in (("Thigh", 130), ("Shank", 147), ("HipRise", 95)):
    add("parameters.add", name=name, expression=f"{value} mm")

ax = f"-{a}*Thigh+{c}*Shank"
az = f"-{b}*Thigh-{d}*Shank"
for name, matrix in [
    ("Knee", [-a,-b,0,f"-{a}*(Thigh-77.125)", 0,0,1,28, -b,a,0,f"-{b}*(Thigh-77.125)"]),
    ("Ankle", [c,d,0,f"{ax}-{c}*77.125", 0,0,-1,-16, -d,c,0,f"{az}+{d}*77.125"]),
    ("Hip pitch", [-1,0,0,77.125, 0,0,1,-104, 0,1,0,0]),
    ("Hip roll", [0,0,1,94, 0,1,0,65, -1,0,0,117.125]),
    ("Hip yaw", [1,0,0,-77.125, 0,-1,0,-56, 0,0,-1,"40+HipRise"]),
]:
    add("component.insert_design", path=str(root / "DB-KNE-001_F.sc"),
        name=name, matrix=matrix, reuse=False)
add("occurrence.ground", occurrence="Knee", grounded=False)
write("stages")


def box(name, corner, size, target=None, cut=False):
    mode = dict(operation="cut" if cut else "join", targets=[target]) if target else dict(body_name=name)
    add("solid.box", name=name, corner=corner, length=size[0], width=size[1], height=size[2], **mode)


def cyl(name, base, axis, radius, height, target=None, cut=True):
    mode = dict(operation="cut" if cut else "join", targets=[target]) if target else dict(body_name=name)
    add("solid.cylinder", name=name, base=base, axis=axis, radius=radius, height=height, **mode)


def paint(bodies, color):
    add("appearance.assign", bodies=bodies, color=color)


def offset(expr, n):
    return f"({expr})+({n})"


yaw, roll, pitch, knee, hock = "Yaw carrier", "Roll yoke", "Thigh coupler", "Shank coupler", "Hock"
box(yaw, [30,-67,"HipRise-22"], [20,22,"200-HipRise"])
cyl("Yaw drum saddle", [0,-56,"HipRise-30"], "Z",33,50,yaw)
box("Roll fork seat", [50,-67,162], [26,142,16], yaw)
box(roll, [133,-25,29], [24,61,22])
cyl("Roll drum saddle", [130,65,40], "X",33,30,roll)
box("Roll riser", [133,-25,51], [24,16,26], roll)
box("Across pitch motor", [122,-138,61], [35,113,16], roll)
box("Pitch fork seat", [122,-138,-12], [16,16,73], roll)
box(pitch, [-51,-65,-11], [21,24,22])
cyl("Pitch drum saddle", [0,-70,0], "Y",33,36,pitch)
box("Inboard thigh return", [-51,-41,-8], [16,25,16], pitch)
box("Thigh offset", [-51,-16,-8], [57,14,16], pitch)
box("Knee fork seat", [-6,-2,-6], [12,12,12], pitch)
kx, kz = f"-{a}*Thigh", f"-{b}*Thigh"
box(knee, [offset(kx,-6),67,offset(kz,-53)], [20,24,25])
cyl("Knee drum saddle", [kx,63,kz], "Y",33,33,knee)
box("Shank offset", [offset(kx,-4),2,offset(kz,-53)], [16,65,14], knee)
box("Ankle fork seat", [offset(kx,-2),2,offset(kz,-39)], [12,10,"Shank-118"], knee)
box("Driver board relief", [offset(kx,-10),0,offset(kz,-56)], [30,6,24], knee, cut=True)
box(hock, [offset(ax,-8),-79,offset(az,-58)], [24,24,30])
cyl("Ankle drum saddle", [ax,-83,az], "Y",33,34,hock)
box("Hock foot flange", [offset(ax,16),-79,offset(az,-58)], [18,24,10], hock)
paint([yaw,roll,pitch,knee,hock], "#e4a73d")
write("links")

heel, toe = "Foot plate", "Passive toe"
for name, start, length in [(heel,-50,104),(toe,66,44)]:
    box(name, [offset(ax,start),-96,offset(az,-70)], [length,80,12])
    x = -50 if name == heel else 110
    add("solid.fillet", name=name+" corner radii", body=name, radius=12,
        edges=[[x-16.893,y,-323.82] for y in (-96,-16)])
for i,(name,y,w) in enumerate([(heel,-94,18),(toe,-75,38),(heel,-36,18)]):
    box(f"Leaf {i+1}", [offset(ax,54 if name==heel else 60),y,offset(az,-69)], [6,w,10],name)
    cyl(f"Knuckle {i+1}",[offset(ax,60),y,offset(az,-64)],"Y",5,w,name,False)
for name in (heel,toe):
    cyl(name+" pin bore",[offset(ax,60),-97,offset(az,-64)],"Y",2.2,82,name)
cyl("Toe pivot",[offset(ax,60),-96,offset(az,-64)],"Y",2,80)
paint([heel], "#385775")
paint([toe], "#ed7936")
paint(["Toe pivot"], "#aebbc8")
write("foot")
