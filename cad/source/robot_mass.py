# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["numpy>=2,<3"]
# ///
"""DB-BOT-001 A mass budget. Run: uv run cad/source/robot_mass.py"""
from collections import Counter
import json
from pathlib import Path
import re
import subprocess
from tempfile import TemporaryDirectory

import numpy as np


SOURCE = Path(__file__).resolve().parent
MODEL = SOURCE / "DB-BOT-001_A.sc"
APP = Path("/Applications/BambuStudio.app/Contents")
PROFILES = {"process": "0.20mm Standard @BBL P2S", "machine": "Bambu Lab P2S 0.4 nozzle",
            "filament": "Generic PETG @BBL P2S"}
PRINTS = Counter({"Chassis": 2, "Holder": 10, "Input": 10, "Brace": 10,
                  "Slider A": 10, "Slider B": 10, "Output": 2, "Roll Output": 2,
                  "Pitch Output": 2, "Knee Output": 2, "Ankle Output": 2,
                  "Passive toe": 2, "Pelvis deck": 1, "Vented cowl": 1})
SETTINGS = [(2, 15), (4, 30)]
BATTERY_G = (750, 900)


def profile(kind):
    base = APP / "Resources/profiles/BBL" / kind
    name, settings = PROFILES[kind], {}
    while name:
        data = json.loads(next(base.rglob(name + ".json")).read_text())
        settings = data | settings
        name = data.get("inherits")
    settings.pop("inherits", None)
    return settings


def orient(path, name):
    """Rotate binary STL to put the large drum axis vertical, or foot sole down."""
    if name not in ("Roll Output", "Pitch Output", "Knee Output", "Vented cowl"):
        return
    rotation = {"Roll Output": [[0, 0, -1], [0, 1, 0], [1, 0, 0]],
                "Vented cowl": [[1, 0, 0], [0, -1, 0], [0, 0, -1]]}
    mat = np.array(rotation.get(name, [[1, 0, 0], [0, 0, -1], [0, 1, 0]]))
    with path.open("r+b") as f:
        f.seek(80)
        n = int.from_bytes(f.read(4), "little")
        tris = np.fromfile(f, dtype=[("xyz", "<f4", (4, 3)), ("attr", "<u2")])
        assert len(tris) == n
        tris["xyz"] = tris["xyz"] @ mat.T
        f.seek(84)
        tris.tofile(f)


def slice_prints(folder):
    files = {name: folder / f"part{i}.stl" for i, name in enumerate(PRINTS)}
    commands = [dict(command="file.export", params=dict(path=str(path), bodies=[name]))
                for name, path in files.items()]
    subprocess.run(["solidcraft-cli", "run", "-", "--in", MODEL, "--quiet"],
                   input=json.dumps(commands), text=True, check=True)
    for name, path in files.items():
        orient(path, name)
    for kind in PROFILES:
        (folder / (kind + ".json")).write_text(json.dumps(profile(kind)))
    process = profile("process")
    process.update(curr_bed_type="Textured PEI Plate", brim_type="no_brim", enable_support="0")
    results = {name: [] for name in PRINTS}
    for walls, infill in SETTINGS:
        process.update(wall_loops=str(walls), sparse_infill_density=f"{infill}%")
        (folder / "process.json").write_text(json.dumps(process))
        for name, path in files.items():
            output = folder / "plate_1.gcode"
            output.unlink(missing_ok=True)
            subprocess.run([APP / "MacOS/BambuStudio", "--datadir", str(folder / "config"),
                            "--load-settings", "machine.json;process.json", "--load-filaments",
                            "filament.json", "--arrange", "1", "--slice", "0",
                            "--outputdir", ".", path.name], check=True, cwd=folder)
            with output.open() as f:
                header = f.read(200000)
            for key in ("filament_density = 1.27", f"wall_loops = {walls}",
                        f"sparse_infill_density = {infill}%", "printer_model = Bambu Lab P2S",
                        "top_shell_layers = 5", "bottom_shell_layers = 3"):
                if "; " + key not in header:
                    raise ValueError(f"Check slicer preset: {key}")
            grams = float(re.search(r"total filament weight \[g\] : ([\d.]+)", header)[1])
            if grams <= 0:
                raise ValueError(name)
            results[name].append(grams)
            print(walls, infill, name, grams, flush=True)
    return results


def main():
    data = json.loads(subprocess.check_output(["solidcraft-cli", "eval", MODEL]))
    bodies = data["bodies"]
    assert len(bodies) == 429 and all(b["closed"] for b in bodies)
    volumes = {b["name"]: b["volume_mm3"] for b in bodies}
    printed = [b for b in bodies if b["material"] == "PETG solid study"
               or b["name"] in ("Pelvis deck", "Vented cowl") or b["name"].startswith("Passive toe")]
    assert len(printed) == sum(PRINTS.values())
    assert abs(sum(b["volume_mm3"] for b in printed) -
               sum(volumes[n]*qty for n, qty in PRINTS.items())) < 1
    steel = [b for b in bodies if b["material"] == "Steel" or
             b["name"].startswith(("Lid M3", "Toe pin")) or
             re.search(r"(?:^| )Screw [AB](?: \(2\))?$", b["name"])]
    assert len(steel) == 266
    inputs = json.loads((SOURCE / "actuator_assumptions.json").read_text())
    bench = inputs["bench_mass_g"]
    remaining = [b for b in steel if not any(tag in b["name"] for tag in
                 ("Brace M4", "Locknut", "Drum M3", "Rotor CS", "Stator M4", "Stator washer"))]
    assert len(remaining) == 26
    # Eight yaw bolts add 10 mm of nominal Ø4 steel shank each.
    extensions = 8 * 10 * np.pi * 2**2 * .00785
    bearing_g = 2*bench["bearing_40x50x6"] + bench["bearing_15x28x7"]
    drum_g = bench["small_drum_with_four_m3x45"] - bench["four_m3x45"]
    fixed = {"Motors": 10*inputs["motor"]["mass_g"]["value"],
             "Drivers": 10*inputs["driver"]["mass_g_with_4_M3x20_screws"]["value"],
             "Main bearings": 10*bearing_g, "Slider bearings": 10*bench["four_bearings_3x10x4"],
             "Motor screws and washers": 10*bench["four_m4x12_with_washers"],
             "Brace sets": round(10*bench["four_m4x70_with_locknuts"] + extensions, 1),
             "Drum screws": 10*(bench["four_m3x45"] + bench["four_rotor_screws"]),
             "Other hardware": round(sum(b["volume_mm3"] for b in remaining)*.00785, 1),
             "Cord, inserts, magnets": 60, "Torso electronics": 180,
             "Wiring, connectors and straps": 250, "Soles and bumpers": 100}
    print(fixed, flush=True)
    with TemporaryDirectory() as tmp:
        slices = slice_prints(Path(tmp))
    total = np.zeros(3)
    for name, qty in PRINTS.items():
        mass = np.array([*slices[name], volumes[name]*.00127])*qty
        print(name, qty, mass.round(1))
        total += mass
    print("All prints (g)", total.round(1))
    # Show the bench drum as a proxy separately from the PETG slice scenarios.
    correction = PRINTS["Input"] * (drum_g - np.array(slices["Input"]))
    for battery in BATTERY_G:
        robot = total + sum(fixed.values()) + battery
        print(f"Robot with {battery} g battery (g)", robot.round(1))
        print("With bench drum instead, two print profiles (g)", (robot[:2] + correction).round(1))


if __name__ == "__main__":
    main()
