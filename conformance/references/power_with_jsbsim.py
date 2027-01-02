"""Compares flights with electric engines and control systems with JSBSim.

    python power_with_jsbsim.py            our own courier in ../../examples
    python power_with_jsbsim.py <folder>   also aircraft that JSBSim publishes
    python power_with_jsbsim.py --write    make the file for the test in Rust anew

The folder is the one that `with_jsbsim.py --fetch` makes. This needs the JSBSim version of
requirements.txt, and cargo.

First the engine alone: the courier with its propeller in many variants, each with a throttle that
moves up and down. Every value of the engine and its forces is compared after every step.

Then whole flights, in which both programs run the control system of the aircraft: the courier,
the F450 under its own controller, and glides of the c172x and the f16. Each has the settings that
its program has by itself first. Then both make small steps on a ball that stands still and is
nearly flat, which shows that the rest is from the steps and the Earth: the f16 flies 6 km, and
the ground of the Earth falls by 3 m until there. So only the flights on the ball have limits.
"""

import csv
import re
import shutil
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from common import Problem, check_versions
from glide_with_jsbsim import EXAMPLES, HEIGHT, LARGE, SMALL, USUAL, distances, start
from ground_with_jsbsim import ANGLES, SPEEDS, apart, program_for
from with_jsbsim import CHECKSUM, COMMIT, FOOT, REPOSITORY, ask, checksum, planet

REFERENCE = REPOSITORY / "crates/rustaerial-session/tests/data/courier-flight.csv"

ENGINE = "propulsion/engine/"
THROTTLE = "fcs/throttle-cmd-norm"
RPM = ENGINE + "propeller-rpm"
VALUES = [RPM, ENGINE + "engine-rpm"]
VALUES += [
    ENGINE + name
    for name in (
        "thrust-lbs",
        "propeller-torque-ftlb",
        "power-hp",
        "propeller-power-ftlbps",
        "current-amperes",
        "advance-ratio",
        "thrust-coefficient",
        "prop-induced-velocity_fps",
        "helical-tip-Mach",
    )
]
VALUES += [f"forces/fb{axis}-prop-lbs" for axis in "xyz"]
VALUES += [f"moments/{axis}-prop-lbsft" for axis in "lmn"]

# What the file for the test in Rust has, every half a second.
STORED = [HEIGHT, *ANGLES, *SPEEDS, THROTTLE, RPM, ENGINE + "thrust-lbs", "fcs/elevator-pos-rad"]
STORED_EVERY = USUAL // 2

# Of the largest size of each value. JSBSim rounds the factors between its units in the fifth or
# sixth digit, and the density of its air is higher by 9e-6. So the speeds differ by up to 8e-5,
# and the thrust of a propeller that is nearly pushed by the air feels that about five times. The
# rest is from the steps, and gets less with them. With these, the engine has the same flight in
# both programs, although their integrators differ.
ALIKE = 1e-3
VARIANT_RATE = 3840

# Below these revolutions in a minute, the quotients of a small speed make much of a small
# difference. Only the speed is compared there.
SLOW = 600

# What is allowed without the Earth, in feet and degrees: with the usual steps, and with small ones.
ALLOWED = (1.0, 0.2)
LEFT = (0.1, 0.02)

# What is changed in the files of the courier: a file, a pattern, and what comes instead.
VARIANTS = {
    "as it is": [],
    "the other way round": [("courier", "<sense> 1", "<sense> -1")],
    "gyroscopic torque of old files": [("propeller", ' version="1.1"', "")],
    "a gear and factors": [
        ("propeller", "<numblades>", "<gearratio>2.5</gearratio><numblades>"),
        (
            "propeller",
            "</propeller>",
            "<ct_factor>1.3</ct_factor><cp_factor>0.8</cp_factor></propeller>",
        ),
    ],
    "a shaft that points up and to the side": [
        (
            "courier",
            r"<roll> 0 </roll> <pitch> -2 </pitch> <yaw> 1 </yaw>",
            "<roll> 20 </roll> <pitch> 35 </pitch> <yaw> -50 </yaw>",
        ),
        (
            "courier",
            r"(<thruster file=.*?<location[^>]*>).*?</location>",
            r"\1 <x> 0.1 </x> <y> 0.3 </y> <z> -0.2 </z> </location>",
        ),
    ],
    "a heavy propeller": [("propeller", "0.00006", "0.004")],
}


@dataclass
class Flight:
    """`commands` gives the controls at a time."""

    root: Path
    name: str
    initial: str
    seconds: float
    commands: Callable[[float], dict]


def fly_jsbsim(flight, names, rate, ball):
    """The values after each step. `ball` is the gravity at a height, both in SI units."""
    with tempfile.TemporaryDirectory() as folder:
        program = program_for(flight.root, flight.name, folder, rate)
        if ball:
            program.load_planet(str(planet(ball[0], Path(folder), ball[1], LARGE)), False)
        program.load_ic(flight.initial, True)
        for path, value in flight.commands(0.0).items():
            program[path] = value
        program.run_ic()
        rows = []
        for step in range(round(flight.seconds * rate)):
            for path, value in flight.commands(step / rate).items():
                program[path] = value
            program.run()
            rows.append({path: program[path] for path in names})
        return rows


def question(flight, names, rate=USUAL):
    steps = range(round(flight.seconds * rate))
    return {
        "file": str(flight.root / "aircraft" / flight.name / f"{flight.name}.xml"),
        "start": flight.initial,
        "set": {} if rate == USUAL else {"simulation/timestep": 1 / rate},
        "read": names,
        "track": [flight.commands(step / rate) for step in steps],
    }


def fly_ours(flight, names, rate=USUAL):
    answer = ask([question(flight, names, rate)])[0]
    if answer["failed"]:
        raise Problem(f"{flight.name} cannot be simulated")
    return answer["rows"]


def world_of(flight):
    """The gravity and the height at the start, for a ball that is like our flat world."""
    asked = {**question(flight, ["simulation/gravity", HEIGHT]), "track": []}
    values = ask([asked])[0]["values"]
    return -values["simulation/gravity"][2], values[HEIGHT] * FOOT


def variant(folder, changes):
    """A courier in a folder of its own, with these changes."""
    home = folder / "aircraft/courier"
    shutil.copytree(EXAMPLES / "aircraft/courier", home)
    # The throttle comes from here, so the speed channel must not set it.
    given = [("courier", 'value="1"> hold/speed-is-on', 'value="0"> hold/speed-is-on')]
    for name, pattern, text in given + changes:
        path = home / "courier.xml" if name == "courier" else home / "Engines" / f"{name}.xml"
        before = path.read_text(encoding="utf-8")
        after, count = re.subn(pattern, text, before, count=1, flags=re.DOTALL)
        if not count:
            raise Problem(f"{path.name} has no {pattern}")
        path.write_text(after, encoding="utf-8")


def throttle(time):
    """From rest to full, then off so that the air turns the propeller, and up again."""
    level = 0.0 if time < 0.1 else 1.0 if time < 1 else 0.0 if time < 2 else 0.2 + 0.2 * (time - 2)
    return {THROTTLE: level}


def variants():
    """What is wrong with the engine alone."""
    for title, changes in VARIANTS.items():
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            variant(root, changes)
            flight = Flight(root, "courier", "launch", 4, throttle)
            ours = fly_ours(flight, VALUES, VARIANT_RATE)
            theirs = fly_jsbsim(flight, VALUES, VARIANT_RATE, world_of(flight))
        worst = {}
        for path in VALUES:
            # Ours shows the speed at which the forces were computed, and JSBSim the next one.
            late = 1 if path.endswith("-rpm") else 0
            pairs = zip(ours[late:], theirs[: len(theirs) - late], strict=True)
            pairs = [(a[path], b[path]) for a, b in pairs if late or a[RPM] > SLOW]
            size = max(abs(b) for _, b in pairs)
            worst[path] = max(abs(a - b) for a, b in pairs) / max(size, 1e-9)
        path = max(worst, key=worst.get)
        print(f"{title}: {len(VALUES)} values, {worst[path]:.1e} apart at most ({path})")
        for path, off in worst.items():
            if not off < ALIKE:
                yield f"{title}: {path} is {off:.2g} of its size away"


def courier(time):
    """A climb, a turn to the right, and faster."""
    return {
        "hold/pitch-rad": 0.06 if time < 5 else 0.2 if time < 15 else 0.05,
        "hold/roll-rad": 0.5 if 20 <= time < 35 else 0.0,
        "hold/speed-fps": 50.0 if time < 40 else 60.0,
    }


COURIER = Flight(EXAMPLES, "courier", "launch", 60, courier)


def f450(time):
    """The commands of its pilot, which its own controller makes turn rates of."""

    def pulse(first, half, size):
        if first < time < first + half:
            return size
        return -size if first + half < time < first + 2 * half else 0.0

    return {
        "fcs/ScasEngage": 1.0,
        "fcs/throttle-cmd-norm": 0.0 if time < 1 else 0.7 if time < 3 else 0.6,
        "fcs/aileron-cmd-norm": pulse(5, 1, 0.2),
        "fcs/elevator-cmd-norm": pulse(8, 1, 0.2),
        "fcs/rudder-cmd-norm": 0.5 if 11 < time < 13 else 0.0,
    }


def c172x(time):
    # Its load is heavier on the right.
    return {
        "fcs/aileron-cmd-norm": -0.02 if 5 < time < 7 else -0.12,
        "fcs/elevator-cmd-norm": -0.05 if 12 < time < 14 else 0.0,
    }


def f16(time):
    # Without an elevator it dives.
    return {
        "fcs/elevator-cmd-norm": -0.08 if 12 < time < 14 else -0.03,
        "fcs/aileron-cmd-norm": 0.05 if 5 < time < 7 else 0.0,
    }


def problems(published):
    """Prints all comparisons, and gives what is wrong."""
    yield from variants()
    flights = [COURIER]
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        if published:
            for part in ("engine", "systems"):
                shutil.copytree(published / part, root / part)
            for name in ("F450", "c172x", "f16"):
                shutil.copytree(published / "aircraft" / name, root / "aircraft" / name)
            for name, speed in (("c172x", 70), ("f16", 300)):
                (root / f"aircraft/{name}/glide.xml").write_text(start(speed, -5), "utf-8")
            flights += [
                Flight(root, "F450", "initGrnd", 20, f450),
                Flight(root, "c172x", "glide", 60, c172x),
                Flight(root, "f16", "glide", 40, f16),
            ]
        for flight in flights:
            yield from compare(flight)
    with REFERENCE.open(encoding="utf-8", newline="") as file:
        stored = [{path: float(row[path]) for path in STORED} for row in csv.DictReader(file)]
    # Processors differ in the last digits.
    if any(apart(stored, courier_rows(), path)[0] > 1e-5 for path in STORED):
        yield f"{REFERENCE.name} is not what JSBSim gives; make it anew with --write"


def courier_rows():
    return fly_jsbsim(COURIER, STORED, USUAL, None)[STORED_EVERY - 1 :: STORED_EVERY]


def write():
    """The flight of the courier, for crates/rustaerial-session/tests/jsbsim.rs."""
    with REFERENCE.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(["time", *STORED])
        for number, row in enumerate(courier_rows(), 1):
            time = number * STORED_EVERY / USUAL
            writer.writerow([time, *(f"{row[path]:.10g}" for path in STORED)])


def compare(flight):
    names = [HEIGHT, *ANGLES]
    has_engine = flight.name in ("courier", "F450")
    if has_engine:
        names.append(ENGINE + "thrust-lbs")
    found = {}
    for title, rate, ball in (
        ("with the settings of each program", USUAL, None),
        ("without the Earth", USUAL, world_of(flight)),
        ("without the Earth and with small steps", SMALL, world_of(flight)),
    ):
        ours, theirs = fly_ours(flight, names, rate), fly_jsbsim(flight, names, rate, ball)
        found[title] = distances(ours, theirs)
        height, angle = found[title]
        line = f"{flight.name} {title}: {height:.3f} ft and {angle:.4f} degrees"
        if has_engine:
            path = ENGINE + "thrust-lbs"
            thrust = max(abs(a[path] - b[path]) for a, b in zip(ours, theirs, strict=True))
            line += f", {thrust:.2g} lbf"
        print(line, flush=True)
    _, usual, small = found.values()
    for values, limits in ((usual, ALLOWED), (small, LEFT)):
        # A flight into the ground or with a value that is no number is wrong too.
        if not all(value < limit for value, limit in zip(values, limits, strict=True)):
            yield f"{flight.name}: {values[0]:.3g} ft and {values[1]:.3g} degrees"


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
                if checksum(published) != CHECKSUM:
                    raise Problem(f"the files in {published} are not those of {COMMIT}")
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
