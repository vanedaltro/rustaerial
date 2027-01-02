"""Compares aircraft in our engine with the same aircraft in JSBSim.

    python with_jsbsim.py                    our own aircraft in ../jsbsim/aircraft
    python with_jsbsim.py --fetch <folder>   get the aircraft that JSBSim publishes
    python with_jsbsim.py <folder>           compare those too

At one moment of a flight it reads each name that JSBSim lists in both programs. This
shows that a name means the same, in the same unit. A name that we do not have must be
one that another change brings.

The folder gets a checkout at COMMIT with the aircraft and the parts that they use, about
6 MB. It must be outside of this repository: JSBSim is under the LGPL, and none of its
files belong here. They are only read. This needs the JSBSim version of requirements.txt,
and cargo.
"""

import hashlib
import json
import math
import re
import shutil
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

import jsbsim

from common import Problem, check_versions

REPOSITORY = Path(__file__).resolve().parents[2]
OWN = REPOSITORY / "conformance/jsbsim"

# The commit of the tag v1.3.3, the folders with aircraft, and the checksum of `checksum`.
COMMIT = "66f7fafc07fe13e7ede9db20873030fed2881713"
FOLDERS = ("aircraft", "engine", "systems")
CHECKSUM = "1d3a503b3507625c54cb7528c5e80c06379a55dd5d6f987b81d1e17b08600cc6"

# The units are compared with these. Together they have nearly every name that exists.
PUBLISHED = ("c172x", "f16", "737", "ball", "F450")

FOOT = 0.3048
EARTH_RADIUS = 6378137.0

# Where it is and how it moves: every angle and speed is different, so that no mistake in
# an axis or sign stays hidden.
STATE = {
    "ic/h-sl-ft": 4000.0,
    "ic/lat-gc-rad": 0.0,
    "ic/long-gc-rad": 0.0,
    "ic/terrain-elevation-ft": 0.0,
    "ic/phi-rad": 0.2,
    "ic/theta-rad": 0.1,
    "ic/psi-true-rad": 0.7,
    "ic/u-fps": 200.0,
    "ic/v-fps": 12.0,
    "ic/w-fps": 17.0,
    "ic/p-rad_sec": 0.11,
    "ic/q-rad_sec": 0.07,
    "ic/r-rad_sec": -0.05,
}
WIND = {
    "atmosphere/wind-north-fps": 11.0,
    "atmosphere/wind-east-fps": -7.0,
    "atmosphere/wind-down-fps": 3.0,
}

# JSBSim rounds what it converts with, and its air at sea level has 8.8e-6 more density. All
# forces have that, and differences of forces have more of it.
TOLERANCE = 2e-5

# What follows from the motion alone. The rest needs the engines, tanks and controls of a
# published aircraft, so only our own aircraft compares it.
MOTION = (
    r"(atmosphere|attitude|flight-path|metrics|velocities)/"
    r"|position/(?!vrp)|aero/((mag-)?(alpha|beta)-|alpha-wing|qbar|bi2vel|ci2vel|Re$)(?!max|min)"
)

# A wheel that a control system steers has its order in a number of our own.
INVENTED = {"fcs/steer-order-deg"}

# The name in the warning about a value that another change brings.
NOT_YET = r"'([^']*)' is not simulated yet"

# Names whose values cannot be the same.
WITHOUT_COMPARISON = {
    # It is the largest number that a computer has. Ours also fits into f32.
    "ground/maximum-force-lbs",
}


def checksum(folder):
    """One checksum for all files that can be read, and their names."""
    total = hashlib.sha256()
    paths = [path for name in FOLDERS for path in (folder / name).rglob("*") if path.is_file()]
    for path in sorted(paths, key=lambda path: path.relative_to(folder).as_posix()):
        total.update(path.relative_to(folder).as_posix().encode() + b"\0")
        total.update(hashlib.sha256(path.read_bytes()).digest())
    return total.hexdigest()


def fetch(folder):
    folder.mkdir(parents=True)
    for command in (
        ["init", "--quiet"],
        # The checksum is that of the files as they are published.
        ["config", "core.autocrlf", "false"],
        ["remote", "add", "origin", "https://github.com/JSBSim-Team/jsbsim"],
        ["sparse-checkout", "set", *FOLDERS],
        ["fetch", "--quiet", "--depth=1", "--filter=blob:none", "origin", COMMIT],
        ["checkout", "--quiet", "--detach", COMMIT],
    ):
        subprocess.run(["git", "-C", str(folder), *command], check=True)


def ask(questions):
    """The answers of our engine, see crates/rustaerial-session/examples/aircraft.rs."""
    command = ["cargo", "run", "-q", "--locked", "-p", "rustaerial-session", "--example"]
    output = subprocess.run(
        [*command, "aircraft"],
        cwd=REPOSITORY,
        input="".join(json.dumps(question) + "\n" for question in questions),
        stdout=subprocess.PIPE,
        encoding="utf-8",
        check=True,
    ).stdout
    answers = [json.loads(line) for line in output.splitlines()]
    for question, answer in zip(questions, answers, strict=True):
        if "error" in answer:
            raise Problem(f"{question.get('file')}: {answer['error']}")
    return answers


def without_controls(root, name, folder):
    """Copies an aircraft and its systems into a folder, with all channels switched off.

    To compare the rest of an aircraft, our engine gets what the controls of JSBSim do. Then ours
    must not write over it. `controls_with_jsbsim.py` compares control systems.
    Their delays go too: they never run, but would ask for room for 2e12 numbers when a step of
    1e-12 s looks at a single moment.
    """
    for part in (f"aircraft/{name}", "systems"):
        if (root / part).exists():
            shutil.copytree(root / part, folder / part)
    for path in folder.rglob("*.xml"):
        text = path.read_text(encoding="utf-8", errors="surrogateescape")
        text = re.sub(r"(<channel\b[^>]*?)\s+execute\s*=\s*(\"[^\"]*\"|'[^']*')", r"\1", text)
        text = re.sub(r"<channel\b", '<channel execute="fcs/is-never-on"', text)
        text = re.sub(r"<delay\b.*?</delay>", "", text, flags=re.DOTALL)
        sections = r"(<(?:flight_control|autopilot|system)\b[^>]*(?<!/)>)"
        text = re.sub(sections, r"\1<property>fcs/is-never-on</property>", text)
        path.write_text(text, encoding="utf-8", errors="surrogateescape")
    return folder


def has(program, name):
    """Whether JSBSim has a property. Its list leaves out those with others below them."""
    try:
        program[name]
    except KeyError:
        return False
    return True


def planet(gravity, folder, height=STATE["ic/h-sl-ft"] * FOOT, size=1):
    """A ball that stands still, with this gravity where the aircraft is.

    Our world is flat and has the turning of the Earth only in its gravity, so all that
    is left is how much a ball differs from a plane. `size` makes it larger than the Earth.
    """
    surface = EARTH_RADIUS * size
    radius = surface + height
    path = folder / "planet.xml"
    path.write_text(
        f"""<planet name="Ball">
          <semimajor_axis unit="M"> {surface} </semimajor_axis>
          <semiminor_axis unit="M"> {surface} </semiminor_axis>
          <rotation_rate unit="RAD/SEC"> 0 </rotation_rate>
          <GM unit="FT3/SEC2"> {gravity * radius**2 / FOOT**3!r} </GM>
          <J2> 0 </J2>
        </planet>""",
        encoding="utf-8",
    )
    return path


def fly_jsbsim(root, name, gravity, properties, others):
    """All values in JSBSim at STATE, with those of `others` that its list leaves out."""
    jsbsim.FGJSBBase().debug_lvl = 0
    with tempfile.TemporaryDirectory() as folder:
        program = jsbsim.FGFDMExec(str(root))
        program.set_debug_level(0)
        # Some aircraft write a file even so.
        program.disable_output()
        program.set_output_path(folder)
        program.load_planet(str(planet(gravity, Path(folder))), False)
        if not program.load_model(name):
            raise Problem(f"JSBSim does not load {name}")
        for path, value in STATE.items():
            program[path] = value
        program.run_ic()
        # These would be lost before. Some values are those of the step before, so nothing
        # moves until all belong to this moment.
        for path, value in (WIND | properties).items():
            program[path] = value
        program.suspend_integration()
        for _ in range(3):
            program.run()
        # Each line ends with whether it can be changed.
        lines = program.query_property_catalog("").splitlines()
        names = [line.rpartition(" ")[0].strip() for line in lines]
        # It ends the program for names that it could not have.
        folders = {path.partition("/")[0] for path in names} - {"contact", "simulation"}
        others = [path for path in others if path.partition("/")[0] in folders]
        names += [path for path in others if path not in names and has(program, path)]
        return {path: program[path] for path in names}


def our_state(state=STATE):
    """A state for our engine, with x to the north, y to the west and z up."""
    phi, theta, psi = (state[f"ic/{name}-rad"] for name in ("phi", "theta", "psi-true"))
    # Turns about up, left and forward.
    attitude = (1.0, 0.0, 0.0, 0.0)
    for angle, axis in ((-psi, 3), (-theta, 2), (phi, 1)):
        turn = [math.cos(angle / 2), 0.0, 0.0, 0.0]
        turn[axis] = math.sin(angle / 2)
        attitude = product(attitude, turn)
    velocity = [state[f"ic/{axis}-fps"] * FOOT * sign for axis, sign in zip("uvw", (1, -1, -1))]
    rates = [state[f"ic/{axis}-rad_sec"] * sign for axis, sign in zip("pqr", (1, -1, -1))]
    inverse = (attitude[0], *(-part for part in attitude[1:]))
    turned = product(product(attitude, (0.0, *velocity)), inverse)[1:]
    return {"attitude": list(attitude), "velocity": list(turned), "angular_velocity": rates}


def product(a, b):
    return (
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    )


def settings(names):
    """A different value for each number that a control system would set."""
    form = r"(fcs|gear)/(?!mag-).*-(cmd-norm|pos-norm|pos-rad)"
    names = sorted(name for name in names if re.fullmatch(form, name))
    return {name: 0.05 + 0.01 * number for number, name in enumerate(names)}


def compare(root, name):
    """What each program says for each name of JSBSim, and what another change brings."""
    path = root / "aircraft" / name / f"{name}.xml"
    first = {"file": str(path)}
    known = ask([first, first | {"read": ["simulation/gravity"]}])
    gravity = -known[1]["values"]["simulation/gravity"][2]
    # These only have a number that somebody can set.
    unknown = {name for text in known[0]["warnings"] for name in re.findall(NOT_YET, text)}
    known = {path: value for path, value in known[0]["values"].items() if path not in unknown}
    body = next(path for path in known if path.endswith("/angular_velocity")).rpartition("/")[0]
    fixed = settings(known)
    theirs = fly_jsbsim(root, name, gravity, fixed, known)
    changes = {f"{body}/{part}": value for part, value in our_state().items()}
    changes |= WIND | fixed | {"position/h-sl-ft": STATE["ic/h-sl-ft"]}
    names = [path for path in theirs if path in known]
    ours = ask([first | {"set": changes, "read": names}])[0]["values"]
    others = [path for path in theirs if path not in known]
    later = ask([first | {"later": others}])[0]["later"] if others else {}
    # Our own contact model has values in one of these folders too.
    folders = {path.partition("/")[0] for path in theirs} - {"contact", "simulation"}
    invented = [p for p in known if p.partition("/")[0] in folders and p not in theirs]
    # JSBSim has the forces of engines only with engines.
    has_engines = any(path.startswith("propulsion/engine") for path in theirs)
    of_engines = r"(forces|moments)/\w+-prop-.*"
    invented = [path for path in invented if path not in INVENTED]
    invented = [path for path in invented if has_engines or not re.fullmatch(of_engines, path)]
    return theirs, ours, later, invented


def difference(ours, theirs):
    """How much of the larger one, or infinite for a value that is no number."""
    if ours is None:
        return math.inf
    # The rounding of a radius in feet, which no value here feels otherwise.
    if abs(ours - theirs) < 1e-8:
        return 0.0
    return abs(ours - theirs) / max(abs(ours), abs(theirs))


def report(name, found):
    """Prints what is wrong, and returns whether nothing is."""
    theirs, ours, later, invented = found
    is_own = name == "brick"
    wrong = [f"{path} is no name of JSBSim" for path in invented]
    missing = [path for path in later if not later[path]]
    wrong += [f"{path} is missing" for path in missing]
    # Where nothing happens, a wrong unit stays hidden.
    seen, zeros = 0, []
    for path, own in ours.items():
        if path in WITHOUT_COMPARISON or not (is_own or re.match(MOTION, path)):
            continue
        if own == theirs[path] == 0:
            zeros.append(path)
            continue
        seen += 1
        if difference(own, theirs[path]) > TOLERANCE:
            wrong.append(f"{path} is {own!r}, in JSBSim {theirs[path]!r}")
    changes = Counter(change for change in later.values() if change)
    text = ", ".join(f"{count} in {change}" for change, count in sorted(changes.items()))
    print(f"{name}: {len(theirs)} names, {len(ours)} here ({seen} compared); later: {text}")
    if is_own:
        print("  zero in both:", " ".join(zeros))
    for line in wrong:
        print(f"  WRONG {line}")
    return not wrong


def main():
    match sys.argv[1:]:
        case ["--fetch", folder]:
            fetch(Path(folder).resolve())
            return
        case []:
            folder = None
        case [folder] if not folder.startswith("-"):
            folder = Path(folder).resolve()
        case _:
            sys.exit(f"usage: python {sys.argv[0]} [[--fetch] <folder>]")
    try:
        check_versions()
        aircraft = [(OWN, "brick")]
        if folder:
            found = checksum(folder)
            if found != CHECKSUM:
                raise Problem(f"the files in {folder} are not those of {COMMIT}: {found}")
            aircraft += [(folder, name) for name in PUBLISHED]
        # Not a generator, so that one run shows everything.
        is_good = all([report(name, compare(root, name)) for root, name in aircraft])
    except Problem as problem:
        sys.exit(f"error: {problem}")
    if not is_good:
        sys.exit(1)


if __name__ == "__main__":
    main()
