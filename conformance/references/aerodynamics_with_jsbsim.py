"""Compares functions, tables and the forces of the air with JSBSim.

    python aerodynamics_with_jsbsim.py                    our own aircraft in ../jsbsim
    python aerodynamics_with_jsbsim.py <folder>           also four that JSBSim publishes

Each operation of functions, and each kind of table, is computed at 1,000 random inputs, and
the forces and torques of each aircraft in 1,000 random flight states. The folder is the one
that `with_jsbsim.py --fetch <folder>` makes, and nothing in it belongs in this repository.
"""

import math
import random
import re
import sys
import tempfile
from bisect import bisect_right
from pathlib import Path

import jsbsim

import with_jsbsim as shared
from common import Problem, check_versions

COUNT = 1000

# Operations have the same rounding, apart from that of powers, sines and similar.
OPERATION_TOLERANCE = 1e-12

# As a share of the whole force or torque. What is left comes from the units of JSBSim, which
# are rounded.
TOLERANCE = 1e-7

# Every system of axes that forces and torques can have, by what it replaces in our own
# aircraft.
VARIANTS = {
    "wind": {},
    "axial": {"DRAG": "AXIAL", "LIFT": "NORMAL"},
    "xyz": {"DRAG": "X", "SIDE": "Y", "LIFT": "Z"},
    "xyz-stability": {
        "DRAG": 'X" frame="STABILITY',
        "SIDE": 'Y" frame="STABILITY',
        "LIFT": 'Z" frame="STABILITY',
        "ROLL": 'ROLL" frame="STABILITY',
        "PITCH": 'PITCH" frame="STABILITY',
        "YAW": 'YAW" frame="STABILITY',
    },
    "xyz-wind": {
        "DRAG": 'X" frame="WIND',
        "SIDE": 'Y" frame="WIND',
        "LIFT": 'Z" frame="WIND',
        "ROLL": 'ROLL" frame="WIND',
        "PITCH": 'PITCH" frame="WIND',
        "YAW": 'YAW" frame="WIND',
    },
}

# The names of the forces and torques, and of what moves a place to another centre of mass.
FORCES = [f"forces/fb{axis}-aero-lbs" for axis in "xyz"]
TORQUES = [f"moments/{axis}-aero-lbsft" for axis in "lmn"]
POINT = [f"metrics/aero-rp-{axis}-in" for axis in "xyz"]
CENTER = [f"inertia/cg-{axis}-in" for axis in "xyz"]

# Lift depends on the change of the angle of attack in the step before, and that on lift.
ROUNDS = 8

DENSITY = "atmosphere/rho-slugs_ft3"
SOUND = "atmosphere/a-fps"
HEAT = "atmosphere/T-R"

POUND = 0.45359237 * 9.80665

# With the lowest and highest speed in ft/s and altitude in ft.
PUBLISHED = {
    "c172x": ((80, 250), (100, 12000)),
    "f16": ((250, 1100), (100, 45000)),
    "737": ((250, 800), (100, 38000)),
    "T38": ((250, 1300), (100, 45000)),
    "Concorde": ((300, 1800), (100, 55000)),
}


def start(root, name, folder, gravity=32.0 * shared.FOOT, rate=None):
    """A program that can be told to compute one moment after the other. Without `gravity`, it
    keeps the Earth of JSBSim, which is an ellipsoid and turns. Delays are counted while it loads,
    so another `rate` has to be known here."""
    jsbsim.FGJSBBase().debug_lvl = 0
    program = jsbsim.FGFDMExec(str(root))
    program.set_debug_level(0)
    program.disable_output()
    program.set_output_path(str(folder))
    if gravity is not None:
        program.load_planet(str(shared.planet(gravity, folder)), False)
    if rate is not None:
        program.set_dt(1 / rate)
    if not program.load_model(name):
        raise Problem(f"JSBSim does not load {name}")
    return program


def names_in(program):
    lines = program.query_property_catalog("").splitlines()
    return [line.rpartition(" ")[0].strip() for line in lines]


def numbers(chance, number):
    """Inputs for an operation: most of them usual, and some where something changes."""
    kind = number % 10
    if kind == 0:
        return float(chance.randint(-4, 4))
    if kind == 1:
        return chance.randint(-8, 8) / 2
    if kind == 2:
        return chance.choice([0.0, 1.0, -1.0, 1e-9, -1e-9, 1e6, -1e6])
    if kind < 6:
        return chance.uniform(-1, 1)
    return chance.uniform(-20, 20)


def operations():
    """Returns how many functions differ."""
    chance = random.Random(1)
    path = shared.OWN / "aircraft/functions/functions.xml"
    inputs = [f"in/{letter}" for letter in "abcdef"]
    points = [
        {name: numbers(chance, number + 3 * place) for place, name in enumerate(inputs)}
        | {"in/positive": abs(numbers(chance, number)), "in/small": chance.uniform(-1, 1)}
        | {
            "in/whole": float(chance.choice([1, 2, 3, 5, 12, 360, -4])),
            # JSBSim rounds it, and ends the program if it is negative or not one of the four.
            "in/choice": abs(chance.randint(0, 3) + chance.choice([0.0, 0.3, -0.3])),
            # Inside of the tables, at their rows and columns, and beyond them.
            "in/row": chance.choice([chance.uniform(-4, 5), chance.choice([-2.0, -1.0, 0.0, 3.0])]),
            "in/column": chance.choice([chance.uniform(-3, 4), chance.choice([-1.0, 0.5, 2.0])]),
            "in/table": chance.choice([chance.uniform(-2, 3), chance.choice([-1.0, 0.5, 2.0])]),
        }
        for number in range(COUNT)
    ]
    with tempfile.TemporaryDirectory() as folder:
        program = start(shared.OWN, "functions", Path(folder))
        program.run_ic()
        program.suspend_integration()
        names = [name for name in names_in(program) if name.startswith("out/")]
        theirs = []
        for point in points:
            for name, value in point.items():
                program[name] = value
            program.run()
            theirs.append([program[name] for name in names])
    ours = shared.ask([{"file": str(path), "points": points, "read": names}])[0]["rows"]
    ours = [[row[name] for name in names] for row in ours]
    failed = 0
    for column, name in enumerate(names):
        worst, where, skipped = 0.0, None, 0
        for point, own, other in zip(points, ours, theirs, strict=True):
            own, other = own[column], other[column]
            if not math.isfinite(other):
                # Neither is a number. A state has only finite numbers, so 1e38 stands for
                # infinite there.
                skipped += 1
                wrong = own is not None and abs(own) < 1e37
                off = math.inf if wrong else 0.0
            elif own is None:
                off = math.inf
            else:
                off = abs(own - other) / max(abs(own), abs(other), 1e-300)
            if off > worst:
                worst, where = off, (point, own, other)
        is_wrong = worst > OPERATION_TOLERANCE
        failed += is_wrong
        text = f"WRONG at {where}" if is_wrong else ""
        finite = f", {skipped} without a finite result" if skipped else ""
        print(f"  {name}: {worst:.1e}{finite} {text}")
    return failed


def distributions():
    """Random numbers can only have the same distribution. Returns how many do not."""
    path = shared.OWN / "aircraft/functions/functions.xml"
    names = ["random/normal", "random/uniform", "random/own-normal", "random/own-uniform"]
    count = 5000
    with tempfile.TemporaryDirectory() as folder:
        program = start(shared.OWN, "functions", Path(folder))
        program.run_ic()
        program.suspend_integration()
        theirs = []
        for _ in range(count):
            program.run()
            theirs.append([program[name] for name in names])
    question = {"file": str(path), "steps": 1, "samples": count, "read": names}
    ours = [[row[name] for name in names] for row in shared.ask([question])[0]["rows"]]
    failed = 0
    for name, own, other in zip(names, zip(*ours), zip(*theirs), strict=True):
        # The test of Kolmogorov and Smirnov: how far the shares below a number differ. It
        # finds more than this by chance once in 100,000 runs.
        own, other = sorted(own), sorted(other)
        most = max(abs(bisect_right(own, x) - bisect_right(other, x)) / count for x in own + other)
        is_wrong = most > 2.5 * math.sqrt(2 / count)
        failed += is_wrong
        means = f"mean {sum(own) / count:.3f} and {sum(other) / count:.3f}"
        print(f"  {name}: the shares differ by {most:.3f}, {means} {'WRONG' * is_wrong}")
    return failed


def turned(attitude, vector):
    """A vector of the body along the axes of our world."""
    inverse = (attitude[0], *(-part for part in attitude[1:]))
    return list(shared.product(shared.product(attitude, (0.0, *vector)), inverse)[1:])


def flight(chance, speeds, altitudes):
    """A random motion as JSBSim takes it."""
    speed = chance.uniform(*speeds)
    alpha, beta = math.radians(chance.uniform(-8, 22)), math.radians(chance.uniform(-15, 15))
    is_low = chance.random() < 0.5
    tilt = 0.1 if is_low else 1.0
    turns = [chance.uniform(-0.4, 0.4) for _ in range(3)]
    return {
        # Half of the altitudes are near the ground, where functions feel it, but no wheel.
        "ic/h-sl-ft": chance.uniform(40, 300) if is_low else chance.uniform(*altitudes),
        "ic/phi-rad": chance.uniform(-1, 1) * tilt,
        "ic/theta-rad": chance.uniform(-0.6, 0.6) * tilt,
        "ic/psi-true-rad": chance.uniform(0, 6.2),
        "ic/u-fps": speed * math.cos(alpha) * math.cos(beta),
        "ic/v-fps": speed * math.sin(beta),
        "ic/w-fps": speed * math.sin(alpha) * math.cos(beta),
        "ic/p-rad_sec": turns[0],
        "ic/q-rad_sec": turns[1],
        "ic/r-rad_sec": turns[2],
    }


def forces(root, name, speeds, altitudes):
    """Returns whether the forces of an aircraft are the same."""
    with tempfile.TemporaryDirectory() as folder:
        own = shared.without_controls(root, name, Path(folder))
        return forces_with(own / f"aircraft/{name}/{name}.xml", root, name, speeds, altitudes)


def forces_with(path, root, name, speeds, altitudes):
    """The same with the file for our engine."""
    chance = random.Random(2)
    path = str(path)
    first = {"file": path}
    known, gravity = shared.ask([first, first | {"read": ["simulation/gravity"]}])
    gravity = -gravity["values"]["simulation/gravity"][2]
    writable, known = set(known["writable"]), known["values"]
    body = next(key for key in known if key.endswith("/angular_velocity")).rpartition("/")[0]
    mass = shared.ask([first | {"read": ["inertia/mass-slugs", *CENTER]}])[0]["values"]
    states = [flight(chance, speeds, altitudes) for _ in range(COUNT)]
    # JSBSim rounds the constants of its air. Steep tables over the Mach number make more of
    # that, so here it gets the air that we have.
    heights = [{"position/h-sl-ft": state["ic/h-sl-ft"]} for state in states]
    air = shared.ask([first | {"points": heights, "read": [DENSITY, SOUND]}])[0]["rows"]
    points, theirs = [], []
    with tempfile.TemporaryDirectory() as folder:
        program = start(root, name, Path(folder), gravity)
        every = names_in(program)
        commands = [n for n in every if n.startswith("fcs/") and n.endswith("-cmd-norm")]
        # What the systems of the aircraft compute, or an engine, is given to ours.
        folders = ("fcs/", "gear/gear-pos", "propulsion/", "systems/")
        given = [n for n in every if n in writable and n.startswith(folders)]
        engines = [n for n in every if re.fullmatch("forces/fb[xyz]-prop-lbs", n)]
        settings = {}
        program.run_ic()
        heat = program[HEAT] / program[SOUND] ** 2
        for number, (state, mine) in enumerate(zip(states, air, strict=True)):
            for command in commands:
                # Flaps need many steps to get where they shall be.
                if number % 50 == 0 or not re.search("flap|brake|spoiler", command):
                    settings[command] = chance.uniform(-1, 1)
            for key, value in state.items():
                program[key] = value
            for key in ("ic/lat-gc-rad", "ic/long-gc-rad", "ic/terrain-elevation-ft"):
                program[key] = 0.0
            # A stall lasts until the angle is small again.
            program["ic/w-fps"] = -0.3 * state["ic/u-fps"]
            program.run_ic()
            program["ic/w-fps"] = state["ic/w-fps"]
            program["atmosphere/override/density"] = mine[DENSITY]
            program["atmosphere/override/temperature"] = heat * mine[SOUND] ** 2
            program.run_ic()
            program.suspend_integration()
            # Until all that moves has arrived.
            last = None
            for _ in range(20000):
                for key, value in settings.items():
                    program[key] = value
                program.run()
                now = [program[n] for n in (*FORCES, *TORQUES, *engines)]
                if last and all(abs(a - b) <= 1e-12 * abs(a) for a, b in zip(now, last)):
                    break
                last = now
            else:
                raise Problem(f"{name} does not come to rest at {state}")
            program.resume_integration()
            shared.STATE.update(state)
            # Long enough to be a step, and too short to move.
            point = {"simulation/timestep": 1e-12}
            # It becomes less with the altitude in JSBSim.
            pull = program["accelerations/gravity-ft_sec2"] * shared.FOOT
            point["simulation/gravity"] = [0.0, 0.0, -pull]
            point |= {f"{body}/{part}": value for part, value in shared.our_state().items()}
            point["position/h-sl-ft"] = state["ic/h-sl-ft"]
            point |= {key: program[key] for key in given}
            # Torques are about the centre of mass, which engines and passengers move.
            moved = [program[n] - mass[n] for n in CENTER]
            point |= {n: program[n] - by for n, by in zip(POINT, moved, strict=True)}
            # One of the values is an acceleration, so the engines must push ours too.
            others = [program[n] for n in engines] or [0.0] * 3
            others = [value * POUND * sign for value, sign in zip(others, (1, -1, -1))]
            point[f"{body}/applied_force"] = turned(point[f"{body}/attitude"], others)
            if any(program[f"forces/fb{axis}-gear-lbs"] for axis in "xyz"):
                raise Problem(f"{name} touches the ground at {state}")
            points.append(point)
            theirs.append([program[n] for n in (*FORCES, *TORQUES)])
    read = [*FORCES, *TORQUES]
    ours = shared.ask([first | {"points": points, "steps": ROUNDS, "read": read}])[0]["rows"]
    ours = [[row[name] for name in read] for row in ours]
    is_good = True
    for kind, part in (("force", slice(0, 3)), ("torque", slice(3, 6))):
        found = []
        for state, own, other in zip(states, ours, theirs, strict=True):
            own, other = own[part], other[part]
            found.append((math.dist(own, other) / math.hypot(*other), own, other, state))
        found.sort(key=lambda entry: -entry[0])
        off, own, other, state = found[0]
        print(f"  {name}: {kind} {off:.1e} at most, {found[len(found) // 2][0]:.1e} in the middle")
        if off > TOLERANCE:
            is_good = False
            print(f"    WRONG {own}, in JSBSim {other}, at {state}")
    return is_good


def variants(folder):
    """Writes our own aircraft with every system of axes, and returns their names."""
    text = (shared.OWN / "aircraft/wing/wing.xml").read_text(encoding="utf-8")
    for name, axes in VARIANTS.items():
        path = folder / f"aircraft/{name}/{name}.xml"
        path.parent.mkdir(parents=True)
        new = re.sub('<axis name="([A-Z]+)"', lambda m: f'<axis name="{axes.get(m[1], m[1])}"', text)
        path.write_text(new, encoding="utf-8")
    return list(VARIANTS)


def main():
    match sys.argv[1:]:
        case []:
            published = None
        case [folder] if not folder.startswith("-"):
            published = Path(folder).resolve()
        case _:
            sys.exit(f"usage: python {sys.argv[0]} [<folder>]")
    try:
        check_versions()
        failed = operations() + distributions()
        with tempfile.TemporaryDirectory() as folder:
            own = Path(folder)
            for name in variants(own):
                failed += not forces(own, name, (80, 600), (100, 20000))
        if published:
            if shared.checksum(published) != shared.CHECKSUM:
                raise Problem(f"the files in {published} are not those of {shared.COMMIT}")
            for name, (speeds, altitudes) in PUBLISHED.items():
                failed += not forces(published, name, speeds, altitudes)
    except Problem as problem:
        sys.exit(f"error: {problem}")
    if failed:
        sys.exit(f"{failed} of them differ")


if __name__ == "__main__":
    main()
