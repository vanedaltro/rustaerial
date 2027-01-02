"""Compares the mass, the start and the landing gear of aircraft with JSBSim.

    python ground_with_jsbsim.py            our own aircraft in ../jsbsim/aircraft
    python ground_with_jsbsim.py <folder>   also the aircraft that JSBSim publishes

The folder is the one that `with_jsbsim.py --fetch` makes. This needs the JSBSim version of
requirements.txt, and cargo.

- Mass, centre of mass and inertia of every aircraft.
- Where every file with initial conditions begins, and how it moves and lies in the air.
- Aircraft that stand, roll, brake, slide and are pulled, each sample next to JSBSim.
"""

import math
import sys
import tempfile
import xml.etree.ElementTree as ElementTree
from functools import cache
from pathlib import Path

import jsbsim

from common import Problem, check_versions
from with_jsbsim import (
    CHECKSUM,
    COMMIT,
    FOOT,
    OWN,
    STATE,
    ask,
    checksum,
    our_state,
    planet,
    product,
)

AXES = ("x", "y", "z")
MASS = ["inertia/mass-slugs"]
CENTER = [f"inertia/cg-{axis}-in" for axis in AXES]
INERTIA = [f"inertia/i{pair}-slugs_ft2" for pair in ("xx", "yy", "zz", "xy", "xz", "yz")]

# What a start is, as groups that are compared as a whole: a part that is nearly zero next to
# the others says nothing. Our name, that of JSBSim, and what the group is at least compared
# with. JSBSim's other height counts from the centre of the Earth.
START = {
    "height": (["position/h-sl-ft"], ["position/geod-alt-ft"], 1.0),
    "place": (["position/lat-geod-rad", "position/long-gc-rad"], None, 1.0),
    "velocity": ([f"velocities/v-{axis}-fps" for axis in ("north", "east", "down")], None, 1.0),
    "rates": ([f"velocities/{axis}-rad_sec" for axis in "pqr"], None, 1e-3),
    "wind": ([f"atmosphere/wind-{axis}-fps" for axis in ("north", "east", "down")], None, 1.0),
}

# The specification asks for this.
START_TOLERANCE = 1e-6
# Both programs use each other's numbers only through unit factors. Those of JSBSim for mass and
# inertia in metric units are up to 9e-5 off, and its slug 1.4e-8.
MASS_TOLERANCE = 1e-7
METRIC_TOLERANCE = 1e-4
CENTER_TOLERANCE = 1e-5


def program_for(root, name, folder, rate=None):
    """JSBSim with an aircraft, and without files that it writes. Parts of control systems keep
    the step that there is while they are loaded, so another `rate` has to be known here."""
    jsbsim.FGJSBBase().debug_lvl = 0
    program = jsbsim.FGFDMExec(str(root))
    program.set_debug_level(0)
    program.disable_output()
    program.set_output_path(folder)
    if rate:
        program.set_dt(1 / rate)
    if not program.load_model(name):
        raise Problem(f"JSBSim does not load {name}")
    return program


def begin(program):
    """Puts an aircraft at its start. Returns what JSBSim says if it cannot."""
    try:
        program.run_ic()
    except RuntimeError as error:
        return " ".join(str(error).split())
    return None


def aircraft_of(root):
    """The names of all aircraft in a folder."""
    paths = [path for path in root.glob("aircraft/*/*.xml") if path.stem == path.parent.name]
    # One of them is an empty form with its names in capital letters.
    return sorted(path.stem for path in paths if "<fdm_config" in path.read_text("utf-8", "replace"))


def text_of(root, name):
    """All files in the folder of an aircraft."""
    files = sorted((root / "aircraft" / name).glob("*.xml"))
    return "".join(file.read_text("utf-8", "replace") for file in files)


def has_gas(root, name):
    return "<buoyant_forces" in text_of(root, name)


def is_metric(root, name):
    return "KG*M2" in text_of(root, name)


def starts_of(root, name):
    """The names of the files with initial conditions of an aircraft."""
    for path in sorted((root / "aircraft" / name).glob("*.xml")):
        if ElementTree.parse(path).getroot().tag == "initialize":
            yield path.stem


def distance(ours, theirs, least=0.0):
    """How far two lists of numbers are apart, as a share of the larger one."""
    size = max(math.hypot(*ours), math.hypot(*theirs), least)
    return math.dist(ours, theirs) / size if size else 0.0


@cache
def refused(root):
    """Aircraft that JSBSim does not fly, and why."""
    found = {}
    for name in aircraft_of(root):
        with tempfile.TemporaryDirectory() as folder:
            problem = begin(program_for(root, name, folder))
            if problem:
                found[name] = problem
    return found


def masses(root):
    """The differences of the masses of all aircraft."""
    yield from refused(root).items()
    names = [name for name in aircraft_of(root) if name not in refused(root)]
    files = [str(root / "aircraft" / name / f"{name}.xml") for name in names]
    answers = ask([{"file": file, "read": MASS + CENTER + INERTIA} for file in files])
    for name, answer in zip(names, answers, strict=True):
        with tempfile.TemporaryDirectory() as folder:
            program = program_for(root, name, folder)
            begin(program)
            theirs = [[program[path] for path in group] for group in (MASS, CENTER, INERTIA)]
        ours = [[answer["values"][path] for path in group] for group in (MASS, CENTER, INERTIA)]
        yield name, [
            distance(ours[0], theirs[0]),
            # In inches, next to the size of an aircraft.
            math.dist(ours[1], theirs[1]),
            distance(ours[2], theirs[2]),
        ]


def bodies(root, names):
    """The path of the body of each aircraft in our engine."""
    answers = ask([{"file": str(root / "aircraft" / name / f"{name}.xml")} for name in names])
    ending = "/angular_velocity"
    return {
        name: next(path for path in answer["values"] if path.endswith(ending))[: -len(ending)]
        for name, answer in zip(names, answers, strict=True)
    }


def axes_of(program):
    """JSBSim's axes of the body as the numbers of a matrix, in our axes."""
    # It turns the other way.
    matrix = program.get_propagate().get_Tl2b().T
    sign = (1, -1, -1)
    return [float(matrix[i, j]) * sign[i] * sign[j] for i in range(3) for j in range(3)]


def matrix_of(attitude):
    """The same for our attitude."""
    inverse = (attitude[0], *(-part for part in attitude[1:]))
    columns = [
        product(product(attitude, (0.0, *(float(i == j) for i in range(3)))), inverse)[1:]
        for j in range(3)
    ]
    return [column[i] for i in range(3) for column in columns]


def starts(root):
    """The differences of all starts."""
    names = [name for name in aircraft_of(root) if name not in refused(root)]
    files = [(name, start) for name in names for start in starts_of(root, name)]
    paths_of = bodies(root, sorted({name for name, _ in files}))
    paths = [path for group, _, _ in START.values() for path in group]
    questions = [
        {
            "file": str(root / "aircraft" / name / f"{name}.xml"),
            "start": start,
            "read": [*paths, f"{paths_of[name]}/attitude"],
        }
        for name, start in files
    ]
    for (name, start), answer in zip(files, ask(questions), strict=True):
        with tempfile.TemporaryDirectory() as folder:
            program = program_for(root, name, folder)
            program.load_ic(start, True)
            problem = begin(program)
            if problem:
                yield f"{name}/{start}", problem
                continue
            groups = {}
            for group, (names, other, least) in START.items():
                theirs = [program[path] for path in other or names]
                groups[group] = ([answer["values"][path] for path in names], theirs, least)
            # Angles say little when the nose points straight up.
            ours = matrix_of(answer["values"][f"{paths_of[name]}/attitude"])
            groups["attitude"] = (ours, axes_of(program), 1.0)
        yield f"{name}/{start}", {group: distance(*found) for group, found in groups.items()}


# Aircraft in motion: which one, for how long in s, the height of its centre of mass at the
# start, and what differs from standing still.
MOTIONS = {
    "trike stands": ("trike", 60, 4.45, {"ic/theta-rad": 0.06}, {}),
    "trike rolls and steers": (
        "trike", 20, 4.42,
        {"ic/u-fps": 30.0, "ic/theta-rad": 0.062},
        {"fcs/steer-cmd-norm": 0.1},
    ),
    "trike brakes": (
        "trike", 20, 4.42,
        {"ic/u-fps": 60.0, "ic/theta-rad": 0.062},
        {"fcs/left-brake-cmd-norm": 0.2, "fcs/right-brake-cmd-norm": 0.1},
    ),
    "trike lands hard": ("trike", 10, 5.5, {"ic/u-fps": 70.0, "ic/theta-rad": 0.25}, {}),
    "trike without wheels": ("trike", 1.5, 4.0, {"ic/u-fps": 30.0}, {"gear/gear-pos-norm": 0.0}),
    "trike is towed": (
        "trike", 20, 4.42, {"ic/theta-rad": 0.062}, {"external_reactions/tow/magnitude": 200.0}
    ),
    # The parachute has the axes of the path through the air.
    "trike on a parachute": ("trike", 15, 9000.0, {"ic/u-fps": 200.0, "ic/v-fps": 20.0}, {}),
    "trike is pulled": (
        "trike", 5, 9000.0,
        {"ic/u-fps": 100.0},
        {
            "external_reactions/rope/magnitude": 300.0,
            "external_reactions/twist/magnitude-lbsft": 400.0,
        },
    ),
    "glider stands": ("glider", 60, 2.4, {}, {}),
    "glider slides": ("glider", 15, 2.4, {"ic/u-fps": 30.0, "ic/v-fps": 2.0}, {}),
    "glider brakes": (
        "glider", 15, 2.4, {"ic/u-fps": 30.0}, {"fcs/center-brake-cmd-norm": 0.3}
    ),
}
# Published aircraft that stand for a minute, and the height at which they begin.
STANDING = {"c172x": 4.6, "c310": 5.5, "T37": 5.0, "pa28": 5.0}

HEIGHT, PITCH = "position/h-agl-ft", "attitude/theta-rad"
ANGLES = ["attitude/phi-rad", PITCH, "attitude/psi-rad"]
SPEEDS = [f"velocities/v-{axis}-fps" for axis in ("north", "east", "down")]
VALUES = [HEIGHT, *ANGLES, *SPEEDS]
# How often both are read, and the steps in each second. Each program goes through a step in its
# own way. What comes from that gets smaller with the step, and mistakes do not.
SAMPLE = 0.25
RATES = (120, 960)
# Eight times smaller if it was exactly in proportion.
SHRINKS = 0.2
# A share of the largest value. The rounding of units is below.
SAME = 1e-4
# The specification allows 0.01 for an aircraft that stands. A foot each minute is not standing.
STANDS = 1e-4
CREEP = 1e-5


def move(root, name, seconds, height, start, controls, rate):
    """All samples of VALUES of both programs."""
    file = str(root / "aircraft" / name / f"{name}.xml")
    body = bodies(root, [name])[name]
    state = {path: 0.0 for path in STATE if path != "ic/h-sl-ft"} | start
    gravity = ask([{"file": file, "read": ["simulation/gravity"]}])[0]["values"]
    gravity = -gravity["simulation/gravity"][2]
    changes = {f"{body}/{part}": value for part, value in our_state(state).items()}
    changes |= controls | {"position/h-sl-ft": height, "simulation/timestep": 1 / rate}
    steps, samples = round(SAMPLE * rate), round(seconds / SAMPLE)
    answer = ask(
        [{"file": file, "set": changes, "read": VALUES, "steps": steps, "samples": samples - 1}]
    )[0]
    if answer["failed"]:
        raise Problem(f"{name} cannot be simulated")
    ours = [answer["values"], *answer["rows"]]
    with tempfile.TemporaryDirectory() as folder:
        program = program_for(root, name, folder)
        program.load_planet(str(planet(gravity, Path(folder), height * FOOT)), False)
        program.set_dt(1 / rate)
        for path, value in (state | {"ic/h-sl-ft": height}).items():
            program[path] = value
        program.run_ic()
        for path, value in controls.items():
            program[path] = value
        theirs = []
        for _ in ours:
            for _ in range(steps):
                program.run()
            theirs.append({path: program[path] for path in VALUES})
    return ours, theirs


def apart(ours, theirs, path):
    """The largest difference of a value, and its largest size."""
    differences = [a[path] - b[path] for a, b in zip(ours, theirs, strict=True)]
    if path in ANGLES:
        differences = [math.remainder(difference, math.tau) for difference in differences]
    return max(map(abs, differences)), max(abs(row[path]) for row in theirs)


def motions():
    """What is wrong with the motions of our own aircraft."""
    for title, motion in MOTIONS.items():
        name, *rest = motion
        coarse, fine = (move(OWN, name, *rest, rate) for rate in RATES)
        worst = 0.0
        for path in VALUES:
            (before, _), (after, size) = apart(*coarse, path), apart(*fine, path)
            # Small speeds and angles count next to 1 ft/s and 1 rad.
            enough = max(SHRINKS * before, SAME * max(size, 1.0))
            worst = max(worst, after / max(size, 1.0))
            if not after <= enough:
                yield f"{title}: {path} differs by {before:.2g}, and with small steps {after:.2g}"
        print(f"{title}: at most {worst:.1e} apart with small steps")
        if "stands" in title:
            yield from stands(title, *coarse)


def stands(title, ours, theirs):
    """What is wrong with an aircraft that should have come to rest."""
    for path in (HEIGHT, PITCH):
        a, b = ours[-1][path], theirs[-1][path]
        share = abs(a - b) / max(abs(b), 1e-3)
        print(f"{title}: {path} is {a:.6f} next to {b:.6f}")
        if not share <= STANDS:
            yield f"{title}: {path} is {share:.1e} apart"
    # Twenty seconds are more than enough to come to rest.
    for path in SPEEDS:
        fastest = max(abs(row[path]) for row in ours[round(20 / SAMPLE) :])
        if not fastest <= CREEP:
            yield f"{title}: it still moves with {fastest:.1e} in {path}"


def problems(roots):
    """Prints all comparisons, and gives what is wrong."""
    for root in roots:
        for name, found in masses(root):
            if isinstance(found, str):
                print(f"{name}: JSBSim does not fly it: {found}")
                continue
            if has_gas(root, name):
                print(f"{name}: has gas with a mass, which add-lighter-than-air brings")
                continue
            mass, center, inertia = found
            print(f"{name}: mass {mass:.1e}, centre {center:.1e} in, inertia {inertia:.1e}")
            allowed = METRIC_TOLERANCE if is_metric(root, name) else MASS_TOLERANCE
            if mass > MASS_TOLERANCE or center > CENTER_TOLERANCE or inertia > allowed:
                yield f"{name}: mass, centre or inertia differ"
        for name, found in starts(root):
            if isinstance(found, str):
                print(f"{name}: JSBSim does not fly it: {found}")
                continue
            print(f"{name}:", ", ".join(f"{group} {value:.0e}" for group, value in found.items()))
            if has_gas(root, name.partition("/")[0]):
                # JSBSim moves it when the gas changes its centre.
                continue
            wrong = [group for group, value in found.items() if not value <= START_TOLERANCE]
            if wrong:
                yield f"{name}: {', '.join(wrong)} differ"
    yield from motions()
    for root in roots[1:]:
        for name, height in STANDING.items():
            yield from stands(f"{name} stands", *move(root, name, 60, height, {}, {}, RATES[0]))


def main():
    match sys.argv[1:]:
        case []:
            roots = [OWN]
        case [folder] if not folder.startswith("-"):
            roots = [OWN, Path(folder).resolve()]
        case _:
            sys.exit(f"usage: python {sys.argv[0]} [<folder>]")
    try:
        check_versions()
        for root in roots[1:]:
            found = checksum(root)
            if found != CHECKSUM:
                raise Problem(f"the files in {root} are not those of {COMMIT}: {found}")
        # Not a generator, so that one run shows everything.
        wrong = list(problems(roots))
    except Problem as problem:
        sys.exit(f"error: {problem}")
    for line in wrong:
        print(f"WRONG {line}")
    if wrong:
        sys.exit(1)


if __name__ == "__main__":
    main()
