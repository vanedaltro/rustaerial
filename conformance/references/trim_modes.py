"""Compares the modes of JSBSim's own trim with ours. Used by trim_with_jsbsim.py.

JSBSim stops as soon as little acceleration is left, so this prints what that is. In the state that
it finds, our trim of the same mode must move the same numbers to the same places.
"""

from common import Problem
from trim_common import LARGE, ask, file_of, load
from with_jsbsim import FOOT

# In ft/s^2 and rad/s^2.
ACCELERATIONS = [
    *(f"accelerations/{axis}dot-ft_sec2" for axis in "uvw"),
    *(f"accelerations/{axis}dot-rad_sec2" for axis in "pqr"),
]
GROUND = 2
# Which of them a mode makes vanish, by its number in JSBSim: those of the longitudinal and of the
# ground trim. All others make all of them vanish.
WATCHED = {0: [0, 2, 4], GROUND: [2, 3, 4]}


def found_by_jsbsim(root, case, gravity, folder):
    """What JSBSim's trim moves, and the accelerations that it leaves."""
    # On a ball that is nearly flat, places are rounded to a micrometre, which wheels feel. What
    # stands still does not notice that the Earth is round.
    size = 1 if case.number == GROUND else LARGE
    program = load(root, case.aircraft, gravity, folder, case.height, size)
    flight = case.flight
    begin = {
        "ic/h-sl-ft": case.height / FOOT,
        "ic/vt-fps": flight.get("speed", 0.0) / FOOT,
        "ic/gamma-rad": flight.get("climb angle", 0.0),
        "ic/phi-rad": flight.get("bank", 0.0),
    }
    if case.load_factor:
        begin["ic/targetNlf"] = case.load_factor
    for path, value in begin.items():
        program[path] = value
    program.run_ic()
    for path, value in case.given.items():
        program[path] = value
    try:
        program.do_trim(case.number)
    except RuntimeError as error:
        raise Problem(f"{case.name}: JSBSim says '{error}'") from error
    left = [program[path] for path in ACCELERATIONS]
    return {path: program[path] for path in case.moved}, left


def compare(root, case, folder):
    """Prints the largest difference, and returns whether it is small enough."""
    answer = ask(
        {
            "file": file_of(root, case),
            "height": case.height,
            "flight": {"height": case.height} | case.flight,
            "mode": case.mode,
            "set": case.given,
            "read": [*case.moved],
        }
    )
    if not answer["is steady"]:
        print(f"{case.name}: WRONG: {answer['text']}")
        return False
    theirs, left = found_by_jsbsim(root, case, answer["gravity"], folder)
    ours = answer["read"]
    apart = {path: abs(ours[path] - theirs[path]) / case.moved[path] for path in theirs}
    worst = max(apart, key=apart.get)
    watched = WATCHED.get(case.number, [*range(6)])
    linear = max(abs(left[axis]) for axis in watched if axis < 3)
    angular = max(abs(left[axis]) for axis in watched if axis >= 3)
    most = max(abs(value) for value in answer["left"].values())
    print(
        f"{case.name}: {len(apart)} numbers, largest difference {apart[worst]:.1e} of the range "
        f"({worst}). JSBSim leaves {linear:.1e} ft/s^2 and {angular:.1e} rad/s^2, and we "
        f"{most / FOOT:.1e}"
    )
    is_right = all(value <= case.allowed for value in apart.values())
    if not is_right:
        for path, own in ours.items():
            print(f"  WRONG {path} is {own!r}, in JSBSim {theirs[path]!r}")
    return is_right
