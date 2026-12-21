"""Run the Rev D chassis-only radial load screen with installed SolidCraft TopOpt."""

import argparse
import json
from pathlib import Path
import subprocess


CAD = Path(__file__).resolve().parents[1]
SOURCE = CAD / "source/DB-KNE-001_D.sc"
OUT = CAD / "topopt-results"
SUPPRESS = {"command": "timeline.suppress",
            "params": {"feature": "Six driver side pockets", "suppressed": True}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cli", default="/Applications/SolidCraft.app/Contents/MacOS/solidcraft-cli")
    parser.add_argument("--plugin", type=Path,
                        default=Path.home() / "Library/Application Support/SolidCraft/plugins/topopt")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--setup-only", action="store_true")
    mode.add_argument("--refresh", action="store_true", help="Collect a completed companion solver job")
    args = parser.parse_args()
    cli = [args.cli, "--keep-plugin-approvals"]
    grants = json.loads(subprocess.check_output(cli + ["exec", "plugin.grants", "{}"]))
    grant = next(g for g in grants["grants"] if g["id"] == "topopt" and g["status"] == "current")
    OUT.mkdir(exist_ok=True)

    def run(steps, *extra, source=SOURCE):
        cmd = cli + ["run", "-", "--in", str(source), "--results", *extra]
        p = subprocess.run(cmd, input=json.dumps(steps), capture_output=True, text=True)
        if p.returncode:
            raise SystemExit(p.stderr[-1500:] + p.stdout[-800:])
        result = json.loads(p.stdout)
        return result if isinstance(result, list) else result["results"]

    result = run([SUPPRESS, {"command": "model.faces", "params": {"body": "Chassis"}}])
    faces = {f["name"]: f for f in result[1]["faces"]}

    def select(names):
        return [{"type": "face", "body": "Chassis", "index": faces[n]["index"],
                 "point": faces[n]["point"]} for n in names]

    steps = [SUPPRESS, {"command": "browser.visibility",
                        "params": {"items": ["Chassis"], "visible": True, "isolate": True}}]

    def add(entry, **params):
        steps.append({"command": "plugin.run", "params": {
            "path": str(args.plugin), "entry": entry, "named": True,
            "approval": grant["package_hash"], "params": params}})

    add("design-body", body=[{"type": "body", "name": "Chassis"}], material="petg",
        volume_percent=75, element_size=2, min_member=3, max_elements=200000)
    pads = [f"F{i}:bottom" for i in (113, 115, 117, 119)]
    for pad in pads:
        if abs(faces[pad]["area"] - 138.034) > 0.01:
            raise ValueError("Rev D contact pad geometry changed")
        add("add-support", faces=select([pad]), fix_x=True, fix_y=True, fix_z=True)

    # Project the opposing motor load to the four bore walls with the same
    # line of action as the spindle resultant. Sum of forces and moments = 0.
    force = 100.0
    spindle = "F21:side"
    add("add-load", faces=select([spindle]), mode="vector", fx=-force, fy=0, fz=0,
        magnitude=0, case=1)
    motor = ["F5:side", "F9:side", "F13:side", "F17:side"]
    for name in motor:
        x, _, z = faces[name]["centroid"]
        fz = -force * (faces[spindle]["centroid"][2] - z) / (4 * x)
        add("add-load", faces=select([name]), mode="vector", fx=force/4, fy=0, fz=fz,
            magnitude=0, case=1)

    # Retain spindle, shoulder, brace/driver pilots, stop, motor counterbores,
    # encoder opening, exit notch and all four thigh mount interfaces.
    features = {3, 4, *range(5, 25), 79, 81, 83, 85, *range(113, 121)}
    keep = [n for n in faces if n.partition(":")[0] in {f"F{i}" for i in features}]
    add("keep-face", faces=select(keep), thickness=2)
    source = SOURCE
    stem = "T01_setup" if args.setup_only else "T01"
    if args.refresh:
        steps.clear()
        source = OUT / "T01.sc"
        stem = "T01_result"
        # Refresh only updates the panel. Create Body imports the solver
        # result into document storage. Keep this coarse study as a mesh.
        add("panel", panel="topopt", event="change", path="/mesh/convert_solid",
            row=None, value={"flag": False})
        add("create-body")
        steps.append({"command": "browser.visibility", "params": {
            "items": ["Chassis (2)"], "visible": True, "isolate": True}})
    elif not args.setup_only:
        add("optimize")
    steps.append({"command": "storage.get", "params": {"plugin": "topopt"}})
    results = run(steps, "--save", str(OUT / (stem + ".sc")), source=source)
    study = results[-1]["document"]
    (OUT / (stem + ".json")).write_text(json.dumps(study, indent=2))
    print(stem, "faces retained:", len(keep), "study:", list(study))
    if args.refresh:
        print(json.dumps(study["result"], indent=2))
    else:
        print(json.dumps(results[-2].get("result"))[:1000])


if __name__ == "__main__":
    main()
