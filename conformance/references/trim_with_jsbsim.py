"""Compares steady flights with JSBSim.

    python trim_with_jsbsim.py             our own aircraft
    python trim_with_jsbsim.py <folder>    also aircraft that JSBSim publishes
    python trim_with_jsbsim.py --only <word> [<folder>]    cases with this word in their name

The folder is the one that `with_jsbsim.py --fetch` makes. This needs the JSBSim version of
requirements.txt, and cargo. The cases are in the folder trim_cases, one file for each topic.

Each case is solved twice: by our trim, and here by Newton's method on the accelerations that JSBSim
computes. JSBSim flies over a ball that stands still and is so large that it is nearly flat. Two
things are compared:

- All numbers that were looked for must agree within 1 % of their range, as the specification
  asks. What JSBSim's air has more of density, 8.8e-6, and the rest of the ball leave far less, so
  the script asks for a hundredth of that.
- The state that we find must have no acceleration in JSBSim either, but for the same causes.

Then the modes of JSBSim: there its own trim runs, see trim_modes.py.
"""

import importlib
import math
import pkgutil
import sys
import tempfile
from pathlib import Path

import numpy as np

import trim_cases
import trim_modes
from common import Problem, check_versions
from trim_cases import Free, Mode
from trim_common import ask, file_of, load, prepare
from with_jsbsim import FOOT, REPOSITORY

EXAMPLES = REPOSITORY / "examples"
# The largest difference as a share of the range of a number.
ALLOWED = 1e-4
# The acceleration that may be left in JSBSim, in ft/s^2 and rad/s^2. The density alone makes 2.8e-4
# of the lift, which is the weight.
LEFT = 6e-4
ROUNDS = 30

# What the numbers of a flight are for JSBSim, to see whether it took them.
CHECKED = {
    "speed": ("velocities/vt-fps", 1 / FOOT),
    "climb angle": ("flight-path/gamma-rad", 1.0),
    "angle of attack": ("aero/alpha-rad", 1.0),
    "sideslip": ("aero/beta-rad", 1.0),
}


def turn(axis, angle):
    """The matrix of a turn about x, y or z by the right-hand rule."""
    cos, sin = math.cos(angle), math.sin(angle)
    one, other = (axis + 1) % 3, (axis + 2) % 3
    matrix = np.eye(3)
    matrix[one, one] = matrix[other, other] = cos
    matrix[other, one], matrix[one, other] = sin, -sin
    return matrix


def start_of(flight, height):
    """Initial conditions of JSBSim for a flight. Our bank is one about the path, and that of JSBSim
    one about the nose, so the angles go over the attitude."""
    speed, climb, attack, sideslip, bank, turning, pull_up = (
        flight.get(name, 0.0)
        for name in (
            "speed",
            "climb angle",
            "angle of attack",
            "sideslip",
            "bank",
            "turn rate",
            "pull-up rate",
        )
    )
    path = turn(1, -climb) @ turn(0, bank)
    nose, left, up = (path @ turn(2, sideslip) @ turn(1, -attack)).T
    rates = np.array([0.0, 0.0, turning]) + path @ np.array([0.0, -pull_up, 0.0])
    speed /= FOOT
    return {
        "ic/h-sl-ft": height / FOOT,
        "ic/phi-rad": math.atan2(left[2], up[2]),
        "ic/theta-rad": math.asin(nose[2]),
        "ic/psi-true-rad": -math.atan2(nose[1], nose[0]),
        "ic/u-fps": speed * math.cos(attack) * math.cos(sideslip),
        "ic/v-fps": speed * math.sin(sideslip),
        "ic/w-fps": speed * math.sin(attack) * math.cos(sideslip),
        # Its y and z point the other way.
        "ic/p-rad_sec": rates @ nose,
        "ic/q-rad_sec": -rates @ left,
        "ic/r-rad_sec": -rates @ up,
    }


def found_by_us(root, case):
    """Our answer."""

    def plain(numbers):
        return {
            name: [value.start, value.lower, value.upper] if isinstance(value, Free) else value
            for name, value in numbers.items()
        }

    return ask(
        {
            "file": file_of(root, case),
            "height": case.height,
            "flight": {"height": case.height} | plain(case.flight),
            "controls": plain(case.controls),
            "set": case.given,
            "longitudinal": case.longitudinal,
        }
    )


class Accelerations:
    """The accelerations that JSBSim computes for a case, as a function of its free numbers."""

    def __init__(self, root, case, gravity, folder):
        self.case = case
        self.program = load(root, case.aircraft, gravity, folder, case.height)
        self.names = [
            *(name for name, value in case.flight.items() if isinstance(value, Free)),
            *(name for name, value in case.controls.items() if isinstance(value, Free)),
        ]
        if len(self.names) != len(case.vanish):
            raise Problem(f"{case.name} has {len(self.names)} free numbers, which is not enough")

    def __call__(self, free):
        program, case = self.program, self.case
        values = dict(case.flight) | case.controls | dict(zip(self.names, free, strict=True))
        flight = {name: values[name] for name in case.flight}
        for path, value in start_of(flight, case.height).items():
            program[path] = value
        program.run_ic()
        for path, value in case.given.items():
            program[path] = value
        for path in case.controls:
            program[path] = values[path]
        # Some values are those of the step before, so nothing moves until all belong to this
        # moment.
        program.suspend_integration()
        # As in JSBSim's own trim: lags, limits of rates and hysteresis let their input through, so
        # the controls do not remember the evaluation before.
        program.set_trim_status(True)
        for _ in range(3):
            program.run()
            if case.has_engine:
                # Each time it comes nearer to the end.
                program.get_propulsion().get_steady_state()
        if case.has_engine:
            program.run()
        program.set_trim_status(False)
        program.resume_integration()
        # At rest there is no path, and no angle to it.
        checked = CHECKED if flight.get("speed", 0.0) else {"speed": CHECKED["speed"]}
        for name, (path, factor) in checked.items():
            own, now = flight.get(name, 0.0) * factor, program[path]
            if not math.isclose(now, own, rel_tol=1e-6, abs_tol=1e-6):
                raise Problem(f"{case.name}: JSBSim has {now!r} for the {name}, and not {own!r}")
        return np.array([program[path] for path in case.vanish])


def found_by_jsbsim(accelerations, case):
    """Newton's method with slopes from differences."""
    numbers = case.flight | case.controls
    free = np.array([numbers[name].start for name in accelerations.names])
    for _ in range(ROUNDS):
        left = accelerations(free)
        slopes = np.empty((len(left), len(free)))
        for place in range(len(free)):
            other = free.copy()
            other[place] += 1e-5
            slopes[:, place] = (accelerations(other) - left) / 1e-5
        step = np.linalg.solve(slopes, left)
        # Tables have corners, over which a large step would jump.
        free = free - step * min(1.0, 0.1 / np.abs(step).max())
        if np.abs(step).max() < 1e-9:
            return free
    raise Problem(f"{case.name}: JSBSim has no steady state near the start, {left} is left")


def compare(published, case):
    """Prints the largest differences, and returns whether they are small enough."""
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder) / "aircraft of this case"
        root.mkdir()
        prepare(published if case.is_published else EXAMPLES, case, root)
        if isinstance(case, Mode):
            return trim_modes.compare(root, case, folder)
        return compare_state(root, case, folder)


def compare_state(root, case, folder):
    answer = found_by_us(root, case)
    if not answer["is steady"]:
        print(f"{case.name}: WRONG: {answer['text']}")
        return False
    accelerations = Accelerations(root, case, answer["gravity"], folder)
    ours = np.array([answer["values"][name] for name in accelerations.names])
    left = accelerations(ours)
    theirs = found_by_jsbsim(accelerations, case)
    numbers = case.flight | case.controls
    ranges = np.array([numbers[name].upper - numbers[name].lower for name in accelerations.names])
    apart = np.abs(ours - theirs) / ranges
    worst = int(apart.argmax())
    print(
        f"{case.name}: {len(ours)} numbers, largest difference {apart[worst]:.1e} of the range "
        f"({accelerations.names[worst]}), {np.abs(left).max():.1e} left in JSBSim"
    )
    is_right = bool(apart[worst] <= ALLOWED and np.abs(left).max() <= LEFT)
    if not is_right:
        for name, own, other in zip(accelerations.names, ours, theirs, strict=True):
            print(f"  WRONG {name} is {own!r}, in JSBSim {other!r}")
    return is_right


def all_cases():
    """Those of every file in trim_cases."""
    names = sorted(module.name for module in pkgutil.iter_modules(trim_cases.__path__))
    return [case for name in names for case in importlib.import_module(f"trim_cases.{name}").CASES]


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
        results = [compare(published, case) for case in cases]
    except Problem as problem:
        sys.exit(str(problem))
    if not all(results):
        sys.exit(1)


if __name__ == "__main__":
    main()
