"""Compares linear models of aircraft with JSBSim.

    python linear_with_jsbsim.py             our own aircraft
    python linear_with_jsbsim.py <folder>    also aircraft that JSBSim publishes
    python linear_with_jsbsim.py --only <word> [<folder>]    cases with this word in their name

The folder is the one that `with_jsbsim.py --fetch` makes. This needs the JSBSim version of
requirements.txt, and cargo. The cases are in the folder linear_cases, one file for each topic.

Our trim finds a steady glide, and our linear model belongs to it. JSBSim gets the same flight, over
a ball that stands still and is so large that it is nearly flat. Three things are compared, and NumPy reads the file of each model:

- The eigenvalues with those of a linear model that this script makes of the accelerations of
  JSBSim. The specification asks for 1 percent.
- What the controls do to airspeed, angles of attack and sideslip, roll and pitch at some
  frequencies. This does not depend on which states a model has, so it also checks the matrices for
  inputs and outputs.
- The eigenvalues with those of JSBSim's own linearisation, for published aircraft. It starts all
  engines, so it gets a copy of the aircraft whose engine has no thrust. What else it does
  otherwise is in docs/notes/jsbsim-linearization.md.
"""

import importlib
import json
import pkgutil
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import jsbsim
import numpy as np

import linear_cases
from common import Problem, check_versions
from trim_common import file_of, load
from trim_with_jsbsim import EXAMPLES, start_of
from with_jsbsim import FOOT, REPOSITORY

# What the specification allows, and what the script asks for. The air of JSBSim has 8.8e-6 more
# density, and both programs take differences.
ALLOWED = 0.01
CLOSE = 1e-3
# For JSBSim's own matrices. They leave out what the lift from the rate of the angle of attack does to
# this rate itself, which is 1.0 percent of it for the c172x.
OWN = ALLOWED
# In rad/s, around the motions of the cases.
FREQUENCIES = (0.1, 0.5, 2.0, 10.0)

# The states for JSBSim: initial conditions, how fast each changes, and a step. At 70 knots the c172x
# has an angle of attack that is only 3e-5 from a row of a table, where its slopes change. So the
# steps of the speeds are shorter than that.
STATES = {
    "ic/h-sl-ft": ("velocities/h-dot-fps", 1.0),
    "ic/phi-rad": ("velocities/phidot-rad_sec", 1e-4),
    "ic/theta-rad": ("velocities/thetadot-rad_sec", 1e-4),
    "ic/u-fps": ("accelerations/udot-ft_sec2", 1e-3),
    "ic/v-fps": ("accelerations/vdot-ft_sec2", 1e-3),
    "ic/w-fps": ("accelerations/wdot-ft_sec2", 1e-3),
    "ic/p-rad_sec": ("accelerations/pdot-rad_sec2", 1e-4),
    "ic/q-rad_sec": ("accelerations/qdot-rad_sec2", 1e-4),
    "ic/r-rad_sec": ("accelerations/rdot-rad_sec2", 1e-4),
}
# The outputs of our example, and what 1 in JSBSim is in our unit.
OUTPUTS = {
    "airspeed": ("velocities/vt-fps", FOOT),
    "angle of attack": ("aero/alpha-rad", 1.0),
    "sideslip": ("aero/beta-rad", 1.0),
    "roll": ("attitude/phi-rad", 1.0),
    "pitch": ("attitude/theta-rad", 1.0),
}
# Forces that depend on the rate of the angle of attack see the one of the run before. Each run
# leaves about a hundredth of what is missing.
RUNS = 10


def check_file(path, answer):
    """NumPy has to read from our file what the answer says."""
    with np.load(path, allow_pickle=False) as file:
        for name in "abcd":
            if not np.array_equal(file[name.upper()], np.array(answer[name])):
                raise Problem(f"{path.name} has another {name.upper()}")
        for kind in ("state", "input", "output"):
            if list(file[f"{kind}_names"]) != answer[f"{kind}s"]:
                raise Problem(f"{path.name} has other names for each {kind}")


def found_by_us(root, case, folder):
    """Our answer, see crates/rustaerial-analysis/examples/linear.rs. It writes files there too."""
    question = {
        "file": file_of(root, case),
        "height": case.height,
        "speed": case.speed,
        "controls": case.controls,
        "set": case.given,
    }
    command = ["cargo", "run", "-q", "--locked", "-p", "rustaerial-analysis", "--example", "linear"]
    command += ["--", folder]
    output = subprocess.run(
        command,
        cwd=REPOSITORY,
        input=json.dumps(question) + "\n",
        stdout=subprocess.PIPE,
        encoding="utf-8",
        check=True,
    ).stdout
    answer = json.loads(output)
    if "error" in answer:
        raise Problem(f"{case.name}: {answer['error']}")
    if not answer["is steady"]:
        raise Problem(f"{case.name}: {answer['text']}")
    check_file(Path(folder) / "linear.npz", answer)
    return answer


def flight_of(answer, case):
    """The initial conditions of our flight, and the values of its controls."""
    names = ("climb angle", "angle of attack", "bank")
    flight = {"speed": case.speed} | {name: answer["values"][name] for name in names}
    controls = {path: answer["values"][path] for path in case.controls}
    return start_of(flight, case.height), case.given | controls


def rates(program, start, controls):
    """What JSBSim computes for a state: how it changes, and the outputs."""
    for path, value in start.items():
        program[path] = value
    program.run_ic()
    for path, value in controls.items():
        program[path] = value
    program.suspend_integration()
    for _ in range(RUNS):
        program.run()
    program.resume_integration()
    changes = [program[path] for path, _ in STATES.values()]
    return np.array(changes + [program[path] * factor for path, factor in OUTPUTS.values()])


def linear_by_jsbsim(program, start, controls, inputs):
    """The matrices A, B, C and D from central differences."""
    start = dict.fromkeys(STATES, 0.0) | start
    middle = rates(program, start, controls)
    largest = np.abs(middle[3 : len(STATES)]).max()
    # See trim_with_jsbsim.py: the same flight is steady in JSBSim too.
    if largest > 6e-4:
        raise Problem(f"this is no steady flight for JSBSim: {largest:.1e} is left")
    columns = []
    for path, (_, step) in STATES.items():
        more, less = (
            rates(program, start | {path: start[path] + by}, controls) for by in (step, -step)
        )
        columns.append((more - less) / (2 * step))
    for path in inputs:
        more, less = (
            rates(program, start, controls | {path: controls[path] + by}) for by in (1e-3, -1e-3)
        )
        columns.append((more - less) / 2e-3)
    both, count = np.array(columns).T, len(STATES)
    return both[:count, :count], both[:count, count:], both[count:, :count], both[count:, count:]


def at_their_end(root, name, folder):
    """A copy of an aircraft whose actuators do what they are told at once.

    Nothing moves while JSBSim computes the accelerations of a state, so a lag would never arrive,
    and a hysteresis would stay wherever it was before. Our analysis takes both at their end.
    """
    shutil.copytree(root / "aircraft" / name, folder / "aircraft" / name)
    for part in ("systems", "engine"):
        if (root / part).exists():
            shutil.copytree(root / part, folder / part)
    path = folder / "aircraft" / name / f"{name}.xml"
    text = path.read_text(encoding="utf-8", errors="surrogateescape")
    text = re.sub(r"<(lag|rate_limit|hysteresis_width)\b[^<]*</\1>", "", text)
    # JSBSim's linearisation switches files with results on again.
    text = re.sub(r"<output\s+name=.*?</output>", "", text, flags=re.DOTALL)
    path.write_text(text, encoding="utf-8", errors="surrogateescape")
    return folder


def without_thrust(name, folder):
    """Gives a copy of an aircraft an electric engine that does nothing."""
    (folder / "engine/nothing.xml").write_text(
        '<electric_engine name="nothing"><power unit="WATTS"> 0 </power></electric_engine>\n',
        encoding="utf-8",
    )
    (folder / "engine/straight.xml").write_text('<direct name="straight"/>\n', encoding="utf-8")
    path = folder / "aircraft" / name / f"{name}.xml"
    text = path.read_text(encoding="utf-8", errors="surrogateescape")
    text = re.sub(r"(<engine\s+file=)\"[^\"]*\"", r'\1"nothing"', text)
    text = re.sub(r"(<thruster\s+file=)\"[^\"]*\"", r'\1"straight"', text)
    path.write_text(text, encoding="utf-8", errors="surrogateescape")


def own_eigenvalues(copy, case, answer, output):
    """Those of JSBSim's own linearisation, without the states that nothing depends on."""
    without_thrust(case.aircraft, copy)
    program = load(copy, case.aircraft, answer["gravity"], output, case.height)
    start, controls = flight_of(answer, case)
    rates(program, dict.fromkeys(STATES, 0.0) | start, controls)
    linear = jsbsim.FGLinearization(program)
    unused = ("Psi", "Latitude", "Longitude")
    kept = [place for place, name in enumerate(linear.x_names) if name not in unused]
    return np.linalg.eigvals(linear.system_matrix[np.ix_(kept, kept)])


def apart(ours, theirs):
    """The largest distance from one of our eigenvalues to theirs, as a share of its size, and
    which one. Slow ones are measured against 0.01 rad/s: a hundredth of that is a change over some
    hours."""
    left = list(theirs)
    if len(left) != len(ours):
        raise Problem(f"there are {len(ours)} eigenvalues, and {len(left)} in JSBSim")
    worst = (0.0, 0.0)
    for value in sorted(ours, key=abs, reverse=True):
        nearest = min(left, key=lambda other: abs(other - value))
        left.remove(nearest)
        worst = max(worst, (abs(nearest - value) / max(abs(value), 0.01), value), key=lambda a: a[0])
    return worst


def response(matrices, frequency):
    """What the inputs do to the outputs at this frequency."""
    a, b, c, d = matrices
    return c @ np.linalg.solve(1j * frequency * np.eye(len(a)) - a, b) + d


def compare(root, case):
    """Prints the largest differences, and returns whether they are small enough."""
    with tempfile.TemporaryDirectory() as folder:
        answer = found_by_us(root, case, folder)
    ours = tuple(np.array(answer[name]) for name in "abcd")
    values = np.linalg.eigvals(ours[0])
    # Our routine against that of NumPy.
    own = [complex(*value) for value in answer["eigenvalues"]]
    own += [value.conjugate() for value in own if value.imag > 0]
    routine, _ = apart(own, values)
    if answer["outputs"] != list(OUTPUTS):
        raise Problem("the example has other outputs")
    with tempfile.TemporaryDirectory() as folder, tempfile.TemporaryDirectory() as output:
        copy = at_their_end(root, case.aircraft, Path(folder))
        program = load(copy, case.aircraft, answer["gravity"], output, case.height)
        theirs = linear_by_jsbsim(program, *flight_of(answer, case), answer["inputs"])
        if case.is_published:
            of_jsbsim = own_eigenvalues(copy, case, answer, output)
    distance, worst = apart(values, np.linalg.eigvals(theirs[0]))
    between = 0.0
    for frequency in FREQUENCIES:
        one, other = (response(matrices, frequency) for matrices in (ours, theirs))
        # Each output for itself, over all controls.
        sizes = np.abs(other).max(axis=1)
        between = max(between, (np.abs(one - other).max(axis=1) / sizes).max())
    print(
        f"{case.name}: eigenvalues {distance:.1e} apart (the one at {worst:.4f}), what the controls "
        f"do {between:.1e}, our routine {routine:.1e}"
    )
    is_right = distance <= CLOSE and between <= CLOSE and routine <= 1e-9
    if case.is_published:
        distance, worst = apart(values, of_jsbsim)
        print(f"  JSBSim's own linearisation {distance:.1e} (the one at {worst:.4f})")
        is_right = is_right and distance <= OWN
    if not is_right:
        print("  WRONG")
    return bool(is_right)


def all_cases():
    """Those of every file in linear_cases."""
    names = sorted(module.name for module in pkgutil.iter_modules(linear_cases.__path__))
    return [
        case for name in names for case in importlib.import_module(f"linear_cases.{name}").CASES
    ]


def main():
    words = sys.argv[1:]
    word = ""
    if words[:1] == ["--only"] and len(words) > 1:
        word, words = words[1], words[2:]
    if len(words) > 1 or any(word.startswith("-") for word in words):
        sys.exit(f"usage: python {sys.argv[0]} [--only <word>] [<folder>]")
    published = Path(words[0]).resolve() if words else None
    try:
        check_versions()
        cases = [case for case in all_cases() if word in case.name]
        cases = [case for case in cases if published or not case.is_published]
        if not cases:
            raise Problem(f"no case has '{word}' in its name")
        results = [
            compare(published if case.is_published else EXAMPLES, case) for case in cases
        ]
    except Problem as problem:
        sys.exit(str(problem))
    if not all(results):
        sys.exit(1)


if __name__ == "__main__":
    main()
