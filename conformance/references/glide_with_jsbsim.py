"""Compares glides of a minute with JSBSim.

    python glide_with_jsbsim.py            our own sailplane in ../../examples
    python glide_with_jsbsim.py <folder>   also aircraft that JSBSim publishes
    python glide_with_jsbsim.py --write    make the file for the test in Rust anew

The folder is the one that `with_jsbsim.py --fetch` makes. This needs the JSBSim version of
requirements.txt, and cargo.

Both programs fly each aircraft from the same file with initial conditions, without an engine
that runs and with controls that stay where they are. Each has its own settings: JSBSim its
round Earth that turns, and its integrators; ours the flat one and Runge-Kutta 4. The
specification asks for 1 ft and 0.1 degrees then.

The second comparison shows where the rest comes from: with small steps, on a ball that stands
still and is so large that it is nearly flat, a tenth of that must be left.
"""

import csv
import math
import re
import shutil
import sys
import tempfile
from pathlib import Path


from common import Problem, check_versions
from ground_with_jsbsim import ANGLES, SPEEDS, apart, program_for
from with_jsbsim import (
    CHECKSUM,
    COMMIT,
    FOLDERS,
    FOOT,
    REPOSITORY,
    ask,
    checksum,
    planet,
    without_controls,
)

EXAMPLES = REPOSITORY / "examples"
REFERENCE = REPOSITORY / "crates/rustaerial-session/tests/data/sailplane-glide.csv"

HEIGHT = "position/h-sl-ft"
VALUES = [HEIGHT, *ANGLES, *SPEEDS]

SECONDS = 60
SAMPLE = 0.25
# The steps in each second that both programs make without other orders, and small ones.
USUAL, SMALL = 120, 960

# What the specification allows, in feet and degrees.
ALLOWED = (1.0, 0.1)
# What is left without the Earth and with small steps: JSBSim's air has 8.8e-6 more density, and
# a step still has an eighth of its error.
LEFT = (0.1, 0.01)
# How much larger than the Earth that ball is. On one of its size the path of an aircraft with
# 110 knots bends down by 5e-5 of its weight, which the c310 feels as 0.2 ft.
LARGE = 1000

# Published aircraft: the speed in knots, the path in degrees, and the controls. The load of the
# c172x is heavier on the right, so without an aileron it ends in a steep spiral.
PUBLISHED = {
    "c172x": (70, -5, {"fcs/aileron-cmd-norm": -0.12}),
    "c310": (110, -4, {}),
    "sgs126": (45, -4, {}),
}

# At another place the turning of the Earth shows: in a minute by 0.18 degrees in the heading.
NORTH = 47


def start(speed, path, latitude=0, heading=0):
    """A file with initial conditions."""
    return f"""<initialize name="glide">
      <latitude unit="DEG" type="geod"> {latitude} </latitude>
      <longitude unit="DEG"> 0 </longitude>
      <altitude unit="FT"> 10000 </altitude>
      <psi unit="DEG"> {heading} </psi>
      <vt unit="KTS"> {speed} </vt>
      <gamma unit="DEG"> {path} </gamma>
    </initialize>"""


def controls_of(program):
    """What the control system does, as far as our engine can be told."""
    lines = program.query_property_catalog("fcs/").splitlines()
    return {path: program[path] for path in (line.rpartition(" ")[0].strip() for line in lines)}


def fly_jsbsim(root, name, initial, commands, rate, ball=None):
    """All samples of VALUES, and the positions of the controls before and after. `ball` is the
    gravity at a height, both in SI units, of an Earth that is nearly flat and stands still."""
    with tempfile.TemporaryDirectory() as folder:
        program = program_for(root, name, folder)
        if ball:
            program.load_planet(str(planet(ball[0], Path(folder), ball[1], LARGE)), False)
        program.load_ic(initial, True)
        program.set_dt(1 / rate)
        program.run_ic()
        # The controls take some calls to get there. Nothing moves until then.
        program.suspend_integration()
        for path, value in commands.items():
            program[path] = value
        for _ in range(5):
            program.run()
        program.resume_integration()
        controls = controls_of(program)
        rows = []
        for _ in range(round(SECONDS / SAMPLE)):
            for _ in range(round(SAMPLE * rate)):
                program.run()
            rows.append({path: program[path] for path in VALUES})
        return rows, controls, controls_of(program)


def fly_ours(root, name, initial, controls, rate=USUAL, integrator=None):
    """The same with our engine, and the integrator of the file unless another is named."""
    settings = {"simulation/integrator": integrator} if integrator else {}
    if rate != USUAL:
        settings["simulation/timestep"] = 1 / rate
    question = {
        "file": str(root / "aircraft" / name / f"{name}.xml"),
        "start": initial,
        "set": controls | settings,
        "read": VALUES,
        "steps": round(SAMPLE * rate),
        "samples": round(SECONDS / SAMPLE) - 1,
    }
    answer = ask([question])[0]
    if answer["failed"]:
        raise Problem(f"{name} cannot be simulated")
    return [answer["values"], *answer["rows"]]


def distances(ours, theirs):
    """The largest differences of the height in feet and of the angles in degrees."""
    height = apart(ours, theirs, HEIGHT)[0]
    return height, max(math.degrees(apart(ours, theirs, path)[0]) for path in ANGLES)


def fixed(root, name, initial, commands):
    """The controls that our engine has, when nothing moves them."""
    _, before, after = fly_jsbsim(root, name, initial, commands, USUAL)
    file = str(root / "aircraft" / name / f"{name}.xml")
    writable = set(ask([{"file": file, "start": initial}])[0]["writable"])
    # What only the control system itself uses can move.
    text = Path(file).read_text(encoding="utf-8")
    text = re.sub(r"<(flight_control|autopilot|system)\b.*?</\1>", "", text, flags=re.DOTALL)
    writable = {path for path in writable if path in text}
    controls = {path: value for path, value in before.items() if path in writable}
    moving = [path for path, value in controls.items() if abs(after[path] - value) > 1e-9]
    if moving:
        raise Problem(f"{name}: the controls move: {', '.join(moving)}")
    return controls


def compare(root, name, initial, commands):
    """What is wrong with a glide."""
    with tempfile.TemporaryDirectory() as folder:
        ours = without_controls(root, name, Path(folder))
        return compare_with(ours, root, name, initial, commands)


def compare_with(own, root, name, initial, commands):
    """The same with the folder for our engine."""
    controls = fixed(root, name, initial, commands)
    file = str(root / "aircraft" / name / f"{name}.xml")
    world = {"file": file, "start": initial, "read": ["simulation/gravity", HEIGHT]}
    world = ask([world])[0]["values"]
    ball = (-world["simulation/gravity"][2], world[HEIGHT] * FOOT)

    theirs = fly_jsbsim(root, name, initial, commands, USUAL)[0]
    found = distances(fly_ours(own, name, initial, controls), theirs)
    with_euler = distances(fly_ours(own, name, initial, controls, integrator="euler"), theirs)
    left = distances(
        fly_ours(own, name, initial, controls, SMALL),
        fly_jsbsim(root, name, initial, commands, SMALL, ball)[0],
    )
    print(f"{name}/{initial}: {found[0]:.2f} ft and {found[1]:.3f} degrees apart")
    print(f"  with Euler steps {with_euler[0]:.2f} ft and {with_euler[1]:.3f} degrees")
    print(f"  without the Earth and with small steps {left[0]:.3f} ft and {left[1]:.4f} degrees")
    return found, left


def problems(published):
    """Prints all comparisons, and gives what is wrong."""
    flights = [(EXAMPLES, "sailplane", "launch", {})]
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        if published:
            # Our initial conditions have to be beside the aircraft, whose folder stays as it is.
            for part in FOLDERS[1:]:
                shutil.copytree(published / part, root / part)
            for name, (speed, path, commands) in PUBLISHED.items():
                beside = root / "aircraft" / name
                shutil.copytree(published / "aircraft" / name, beside)
                (beside / "glide.xml").write_text(start(speed, path), "utf-8")
                flights.append((root, name, "glide", commands))
        for flight in flights:
            found, left = compare(*flight)
            for what, values, limits in (("", found, ALLOWED), (" without the Earth", left, LEFT)):
                # A flight into the ground or with a value that is no number is wrong too.
                if not all(value < limit for value, limit in zip(values, limits, strict=True)):
                    yield f"{flight[1]}{what}: {values[0]:.3g} ft and {values[1]:.3g} degrees"
        if published:
            speed, path, commands = PUBLISHED["c172x"]
            text = start(speed, path, NORTH, 90)
            (root / "aircraft/c172x/north.xml").write_text(text, "utf-8")
            print(f"To the east at {NORTH} degrees north, where the Earth turns below:")
            _, left = compare(root, "c172x", "north", commands)
            if not all(value < limit for value, limit in zip(left, LEFT, strict=True)):
                yield f"c172x in the north without the Earth: {left}"
    theirs = fly_jsbsim(EXAMPLES, "sailplane", "launch", {}, USUAL)[0]
    with REFERENCE.open(encoding="utf-8", newline="") as file:
        stored = [{path: float(row[path]) for path in VALUES} for row in csv.DictReader(file)]
    # Processors differ in the last digits.
    if any(apart(stored, theirs, path)[0] > 1e-6 for path in VALUES):
        yield f"{REFERENCE.name} is not what JSBSim gives; make it anew with --write"


def write():
    """The flight of the sailplane, for crates/rustaerial-session/tests/jsbsim.rs."""
    rows = fly_jsbsim(EXAMPLES, "sailplane", "launch", {}, USUAL)[0]
    REFERENCE.parent.mkdir(exist_ok=True)
    with REFERENCE.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["time", *VALUES])
        for number, row in enumerate(rows, 1):
            writer.writerow([number * SAMPLE, *(f"{row[path]:.10g}" for path in VALUES)])


def main():
    try:
        check_versions()
        match sys.argv[1:]:
            case ["--write"]:
                write()
                return
            case []:
                published = None
            case [folder] if not folder.startswith("-"):
                published = Path(folder).resolve()
                found = checksum(published)
                if found != CHECKSUM:
                    raise Problem(f"the files in {published} are not those of {COMMIT}: {found}")
            case _:
                sys.exit(f"usage: python {sys.argv[0]} [<folder> | --write]")
        # Not a generator, so that one run shows everything.
        wrong = list(problems(published))
    except Problem as problem:
        sys.exit(f"error: {problem}")
    for line in wrong:
        print(f"WRONG {line}")
    if wrong:
        sys.exit(1)


if __name__ == "__main__":
    main()
