"""Records the flights of the tour that the program flies by itself, from the folder of the repository:

    cargo run --release -p rustaerial-env --example pick_and_place -- arm.csv
    python3 website/record/tour.py target/release/rustaerial arm.csv

It needs nothing but Python. The other flights of the tour come from flights.py.
"""
import csv
import json
import subprocess
import sys
import tempfile
from pathlib import Path

PROGRAM, ARM = sys.argv[1:3]
DATA = Path("website/public/data")


def save(name: str, data: dict) -> None:
    (DATA / f"{name}.json").write_text(json.dumps(data, separators=(",", ":")))
    print(name, (DATA / f"{name}.json").stat().st_size, "bytes")


def whole(numbers: list[float], scale: float) -> list[int]:
    return [round(number * scale) for number in numbers]


def fly(name: str, body: str, model: str, hertz: int, *options: str) -> None:
    """One flight, in the form of flights.py."""
    with tempfile.TemporaryDirectory() as folder:
        file = Path(folder) / "flight.csv"
        values = [f"body/{body}/position", f"body/{body}/attitude"]
        command = [PROGRAM, "run", model, "--record", str(file), "--rate", str(hertz), *options]
        for value in values:
            command += ["--value", value]
        subprocess.run(command, check=True, capture_output=True)
        with file.open() as lines:
            rows = [[float(number) for number in row[2:]] for row in list(csv.reader(lines))[1:]]
    save(name, {
        "hertz": hertz, "steps": len(rows), "vehicles": 1,
        "position_mm": [n for row in rows for n in whole(row[:3], 1e3)],
        "attitude_1e4": [n for row in rows for n in whole(row[3:], 1e4)],
    })


fly("wind", "drone", "examples/waypoint_drone.xml", 25, "--settle-rotors", "--seconds", "12",
    "--set", "actuator/*/control=2.943", "--at", "2 air/wind=0 9 0", "--at", "6 air/wind=0 0 0")
fly("courier", "courier", "examples/aircraft/courier/courier.xml", 20, "--keyframe", "launch",
    "--seconds", "40", "--set", "hold/roll-rad=0.35")

command = [PROGRAM, "sweep", "examples/tilt_rotor.xml", "--over", "speed=0..20:41",
           "tilt_servo=0..1.6", "--prefer", "power", "--json"]
sweep = json.loads(subprocess.run(command, check=True, capture_output=True, text=True).stdout)["sweep"]
NAMES = ["angle of attack", "joint tilt", "front_left", "front_right", "rear_left", "rear_right"]
rows = []
for point in sweep["points"]:
    assert point["is_steady"], point["values"]
    found = {number["name"]: number["value"] for number in point["numbers"]}
    rows.append([point["values"][0], round(point["power"], 2), *(round(found[name], 4) + 0.0 for name in NAMES)])
save("tilt_rotor", {"columns": ["speed", "power", *NAMES], "rows": rows})

with open(ARM) as lines:
    arm = [[float(number) for number in row] for row in csv.reader(lines)]
# The state has the chassis, five joints and the box: positions in m, attitudes, angles and ways.
save("arm", {"hertz": 25, "steps": len(arm), "numbers": len(arm[0]) - 1,
             "positions_1e4": [n for row in arm for n in whole(row[1:], 1e4)]})
