"""Records the numbers of the page about the engine, from the folder of the repository:

    python3 website/record/engine.py target/debug/rustaerial

Every number comes from the program itself: one step of the example quadcopter for each thrust
that is asked for, and a flight in which the thrust jumps. It needs nothing but Python.
"""
import csv
import json
import subprocess
import sys
import tempfile
from pathlib import Path

PROGRAM, MODEL, STEP = sys.argv[1], "examples/quadrotor.xml", 0.002
HOVER = 1.2 * 9.81 / 4


def run(*options: str) -> dict:
    command = [PROGRAM, "run", MODEL, "--settle-rotors", "--json", *options]
    result = json.loads(subprocess.run(command, check=True, capture_output=True, text=True).stdout)
    return {value["path"]: value["data"] for value in result["final_state"]}


rows = []
for tenths in [*range(81), None]:
    asked = HOVER if tenths is None else tenths / 10
    end = run("--steps", "1", "--set", f"actuator/*/control={asked}")
    rows.append([
        round(asked, 4),
        round(end["rotor/front_left/speed"], 2),
        round(end["battery/pack/voltage"], 3),
        round(end["battery/pack/current"], 3),
        round(end["body/chassis/velocity"][2] / STEP, 3),
    ])
rows.sort()

with tempfile.TemporaryDirectory() as folder:
    file = Path(folder) / "jump.csv"
    run("--steps", "100", "--set", f"actuator/*/control={HOVER}", "--at", "0.02 actuator/*/control=5",
        "--record", str(file), "--rate", "500", "--value", "rotor/front_left/speed")
    with file.open() as lines:
        moments = list(csv.DictReader(lines))
    time = next(name for name in moments[0] if name.startswith("time"))
    speed = next(name for name in moments[0] if name.startswith("rotor/front_left/speed"))
    jump = [[round(float(row[time]), 4), round(float(row[speed]), 2)] for row in moments]

data = {"columns": ["asked_n", "speed_rad_s", "voltage_v", "current_a", "acceleration_m_s2"], "rows": rows, "jump": jump}
Path("website/public/data/engine.json").write_text(json.dumps(data, separators=(",", ":")))
print(len(rows), "rows,", len(jump), "moments")
