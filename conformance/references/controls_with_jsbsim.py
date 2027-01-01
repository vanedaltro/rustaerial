"""Compares control systems with JSBSim, step by step.

    python controls_with_jsbsim.py              all of them
    python controls_with_jsbsim.py <text> ...   those whose file name has one of these texts

Each file in ../jsbsim/controls is the `flight_control` section of an aircraft of its own. Every
property in it that begins with `in/` gets a signal: steps, ramps and random numbers, one after
the other. Both programs then have to show the same numbers in every step, for every output that
is in the folder `out/`, `own/` or `fcs/`. To compare something else, add a file:

- `in/switch-...` is 0 or 1 and changes rarely, `in/whole-...` is a whole number from -3 to 3,
  `in/positive-...` is from 0.1 to 5, and all others are from -2 to 2.
- JSBSim ends the program for a whole-number modulo or division by zero on some processors, so
  keep them out.

Files with a delay also run with other timesteps, for which each delay in seconds has another
number of steps to remember.

It also moves the elevator of our own aircraft `mule`, and finds out which values control systems
see late, and by how many steps.
"""

import math
import random
import re
import sys
import tempfile
from itertools import pairwise
from pathlib import Path

import with_jsbsim as shared
from aerodynamics_with_jsbsim import names_in, start
from common import Problem, check_versions

STEPS = 600

# Of the larger of both numbers. JSBSim keeps doubles too, so only rounding is left. What is
# nearly zero comes from the difference of larger numbers, so its rounding is theirs.
TOLERANCE = 1e-9
ROUNDING = 1e-13

# Other steps in a second than the usual 120, for files with delays.
RATES = (50, 1000)

# The folders with values that follow from forces. JSBSim computes some of them before the forces,
# so they are late for everybody.
AFTER_FORCES = ("accelerations/", "forces/", "moments/")

# The folders with values that change in a flight.
WATCHED = (*AFTER_FORCES, "position/", "attitude/", "velocities/", "aero/", "atmosphere/")
WATCHED += ("flight-path/",)

AXES = ("LIFT", "DRAG", "SIDE", "ROLL", "PITCH", "YAW")

CASES = shared.OWN / "controls"

AIRCRAFT = """<?xml version="1.0"?>
<fdm_config name="{name}" version="2.0">
  <metrics>
    <wingarea unit="M2">1</wingarea><wingspan unit="M">1</wingspan><chord unit="M">1</chord>
  </metrics>
  <mass_balance>
    <ixx unit="KG*M2">1</ixx><iyy unit="KG*M2">1</iyy><izz unit="KG*M2">1</izz>
    <emptywt unit="KG">1</emptywt>
    <location name="CG" unit="M"><x>0</x><y>0</y><z>0</z></location>
  </mass_balance>
  <ground_reactions/>
  {section}
  <aerodynamics> <axis name="DRAG"/> </aerodynamics>
</fdm_config>
"""


def limits(name):
    if name.startswith("in/switch-"):
        return 0.0, 1.0
    if name.startswith("in/whole-"):
        return -3.0, 3.0
    return (0.1, 5.0) if name.startswith("in/positive-") else (-2.0, 2.0)


def signal(kind, name, chance):
    """The numbers of an input in all steps."""
    low, high = limits(name)
    is_whole = name.startswith(("in/switch-", "in/whole-"))
    numbers = []
    value = chance.uniform(low, high)
    slope = 0.0
    for step in range(STEPS):
        if kind == "steps" and step % chance.choice([37, 53, 71]) == 0:
            value = chance.choice([low, high, 0.0 if low <= 0 else low, chance.uniform(low, high)])
        elif kind == "ramps":
            if step % 60 == 0:
                slope = chance.uniform(-1, 1) * (high - low) / 40
            value = min(max(value + slope, low), high)
        elif kind == "random" and (not name.startswith("in/switch-") or chance.random() < 0.05):
            value = chance.uniform(low, high)
        numbers.append(float(round(value)) if is_whole else value)
    # Before the first step, JSBSim runs the controls twice at the start with what is there.
    # Ours do that within the first step.
    return [numbers[0], *numbers]


def rows_of_jsbsim(root, name, tracks, wanted, settings=None, gravity=9.80665, rate=None):
    """What JSBSim shows after each step: of its names, and of those of our engine in `wanted`."""
    with tempfile.TemporaryDirectory() as folder:
        program = start(root, name, Path(folder), gravity, rate)
        # JSBSim leaves out the names of components that have others below them, so the list is
        # also made of ours.
        missing = [name for name in wanted if not program.query_property_catalog(name)]
        if missing:
            raise Problem(f"JSBSim does not have {', '.join(missing)}")
        names = {name for name in names_in(program) if name.startswith(("out/", "own/"))}
        # It is not a value but an order.
        names = {name for name in names if not name.endswith("/initial-integrator-value")}
        names = sorted(names | set(wanted))
        inputs = tracks([name for name in names_in(program) if name.startswith("in/")])
        for key, value in (settings or {"ic/h-sl-ft": 3000.0}).items():
            program[key] = value
        for key, numbers in inputs.items():
            program[key] = numbers[0]
        if not program.run_ic():
            raise Problem(f"JSBSim cannot begin with {name}")
        rows = []
        for step in range(len(next(iter(inputs.values())))):
            for key, numbers in inputs.items():
                program[key] = numbers[step]
            program.run()
            rows.append({name: program[name] for name in names})
    return names, inputs, rows


def rows_of_ours(path, inputs, names, settings=None):
    steps = range(len(next(iter(inputs.values()))))
    track = [{key: numbers[step] for key, numbers in inputs.items()} for step in steps]
    question = {"file": str(path), "track": track, "read": names, "set": settings or {}}
    answer = shared.ask([question])[0]
    warnings = [text for text in answer["warnings"] if "warning" in text]
    if answer["failed"] or warnings:
        raise Problem("\n".join([f"{path} has warnings or fails", *warnings]))
    return answer["rows"]


def compare(title, names, ours, theirs):
    """Returns how many names differ in some step."""
    failed, worst = 0, 0.0
    for name in names:
        size = max(abs(row[name]) for row in theirs)
        for step, (own, other) in enumerate(zip(ours, theirs, strict=True)):
            own, other = own[name], other[name]
            if own is None or not math.isfinite(other):
                off, allowed = math.inf, 0.0
            else:
                off = abs(own - other)
                allowed = TOLERANCE * max(abs(own), abs(other)) + ROUNDING * size
                worst = max(worst, off / max(abs(own), abs(other), 1e-4 * size, 1e-300))
            if off > allowed:
                failed += 1
                print(f"  {title}: WRONG: {name} is {own} next to {other} after step {step + 1}")
                break
    print(f"  {title}: {len(names)} values, {worst:.1e} apart at most")
    return failed


def case(path):
    """Returns how many outputs of one file differ."""
    failed = 0
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        aircraft = root / "aircraft" / path.stem / f"{path.stem}.xml"
        aircraft.parent.mkdir(parents=True)
        section = re.sub(r"<\?xml.*?\?>", "", path.read_text(encoding="utf-8"))
        text = AIRCRAFT.format(name=path.stem, section=section)
        aircraft.write_text(text, encoding="utf-8")
        known = shared.ask([{"file": str(aircraft)}])[0]["values"]
        known = {name for name in known if name.startswith(("out/", "own/", "fcs/"))}
        # Distances need the true Earth. Everything else gets one that stands still, like ours.
        gravity = None if "<waypoint_" in section else 9.80665
        runs = [(kind, None) for kind in ("steps", "ramps", "random")]
        if "<delay" in section:
            runs += [("random", rate) for rate in RATES]
        for kind, rate in runs:
            chance = random.Random(f"{path.stem} {kind}")

            def tracks(inputs, kind=kind, chance=chance):
                if not inputs:
                    raise Problem(f"{path} has no property that begins with in/")
                return {name: signal(kind, name, chance) for name in sorted(inputs)}

            names, inputs, theirs = rows_of_jsbsim(
                root, path.stem, tracks, known, gravity=gravity, rate=rate
            )
            settings = {"simulation/timestep": 1 / rate} if rate else {}
            ours = rows_of_ours(aircraft, inputs, names, settings)
            title = f"{path.stem}, {kind}" + (f", {rate} steps in a second" if rate else "")
            failed += compare(title, names, ours, theirs)
    return failed


def elevator():
    """The way from the stick to the elevator of our own aircraft. Returns how much differs."""
    path = shared.OWN / "aircraft/mule/mule.xml"
    names = ["trim/share", "fcs/pitch-sum", "fcs/elevator-order", "fcs/elevator-servo"]
    names += ["fcs/elevator-pos-rad", "fcs/elevator-pos-deg"]
    # Which of the sections comes first.
    names += ["order/first", "ap/order", "order/last", "ap/runs"]
    failed = 0
    for kind in ("steps", "ramps", "random"):
        chance = random.Random(kind)
        commands = ("fcs/elevator-cmd-norm", "fcs/pitch-trim-cmd-norm")
        inputs = {name: [0.5 * x for x in signal(kind, name, chance)] for name in commands}
        settings = {"ic/h-sl-ft": 3000.0, "ic/u-fps": 80.0}
        _, _, theirs = rows_of_jsbsim(
            shared.OWN, "mule", lambda _, inputs=inputs: inputs, names, settings
        )
        ours = rows_of_ours(path, inputs, names)
        failed += compare(f"elevator, {kind}", names, ours, theirs)
    return failed


def watched(names):
    """Our own aircraft `mule` with a control system that reads each name into `see/v<number>`."""
    text = (shared.OWN / "aircraft/mule/mule.xml").read_text(encoding="utf-8")
    text = re.sub(r"<(system|autopilot)\b.*?</\1>", "", text, flags=re.DOTALL)
    text = text.replace("trim/share", "in/b")
    for order in ("ap/order", "order/first"):
        text = text.replace(f"<input> {order} </input>", "<input> in/b </input>")
    declared = "<property>in/b</property>"
    summers = "".join(
        f'<summer name="see/v{number}"><input>{name}</input></summer>'
        for number, name in enumerate(names)
    )
    # Every force and torque gets another random part in each step, so that no two steps are
    # alike. It goes through the control system, because both programs use what people set at
    # different moments of a step.
    for axis in AXES:
        declared += f"<property>in/{axis}</property>"
        summers += f'<summer name="shake/{axis}"><input>in/{axis}</input></summer>'
        force = f'<function name="shaken/{axis}"><p>shake/{axis}</p></function>'
        text = text.replace(f'<axis name="{axis}">', f'<axis name="{axis}">{force}')
    text = text.replace('<flight_control name="stick">', f"<flight_control>{declared}")
    return text.replace("</flight_control>", f"<channel>{summers}</channel></flight_control>")


def lag(later, earlier, first=4):
    """By how many steps the first list is late, and what is left when it is moved by that. Both
    programs do the first steps in different ways, so those do not count."""
    left = [
        sum(abs(later[step] - earlier[step - steps]) for step in range(first, len(later)))
        for steps in range(3)
    ]
    return left.index(min(left)), min(left)


def lateness():
    """Finds out how many steps late a control system sees each value, by comparing what it saw
    with what both programs showed in the steps before. Returns how many are wrong."""
    steps, chance = 40, random.Random(1)
    known = set(shared.ask([{"file": str(shared.OWN / "aircraft/mule/mule.xml")}])[0]["values"])
    inputs = {f"in/{axis}": [chance.uniform(-20, 20) for _ in range(steps)] for axis in AXES}
    inputs["in/b"] = [chance.uniform(-1, 1) for _ in range(steps)]
    state = {**shared.STATE, "ic/u-fps": 90.0, "ic/v-fps": 6.0, "ic/w-fps": 4.0}
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder)
        program = start(shared.OWN, "mule", root)
        names = [name for name in names_in(program) if name in known and name.startswith(WATCHED)]
        aircraft = root / "aircraft/watched/watched.xml"
        aircraft.parent.mkdir(parents=True)
        aircraft.write_text(watched(names), encoding="utf-8")
        seen = [f"see/v{number}" for number in range(len(names))]
        question = {"file": str(aircraft)}
        first, gravity = shared.ask([question, question | {"read": ["simulation/gravity"]}])
        gravity = -gravity["values"]["simulation/gravity"][2]
        body = next(key for key in first["values"] if key.endswith("/angular_velocity"))
        body = body.rpartition("/")[0]
        mine = {f"{body}/{key}": value for key, value in shared.our_state(state).items()}
        mine["position/h-sl-ft"] = state["ic/h-sl-ft"]
        both = names + seen
        _, _, theirs = rows_of_jsbsim(root, "watched", lambda _: inputs, both, state, gravity)
        ours = rows_of_ours(aircraft, inputs, both, mine)
    failed, found = 0, {}
    for name, sight in zip(names, seen, strict=True):
        shown, other = ([row[name] for row in rows] for rows in (ours, theirs))
        changes, other_changes = ([b - a for a, b in pairwise(rows)] for rows in (shown, other))
        change = sum(map(abs, changes))
        if change <= 1e-9 * max(map(abs, shown)):
            continue
        own, rest = lag([row[sight] for row in ours], shown)
        their, other_rest = lag([row[sight] for row in theirs], other)
        if max(rest, other_rest) > 1e-9 * change:
            raise Problem(f"what the control systems see as {name} is another value")
        # JSBSim shows some of these late itself. The changes tell that best, because the two
        # flights slowly drift apart.
        if name.startswith(AFTER_FORCES):
            their += lag(other_changes, changes)[0]
        found[own] = found.get(own, 0) + 1
        if own != their:
            failed += 1
            print(f"  WRONG: {name} is {own} steps late, and {their} in JSBSim")
    for late, count in sorted(found.items()):
        print(f"  {count} values are {late} steps late")
    return failed


def main():
    check_versions()
    texts = sys.argv[1:]
    paths = sorted(CASES.glob("*.xml"))
    wanted = [path for path in paths if not texts or any(text in path.stem for text in texts)]
    if texts and not wanted:
        raise Problem(f"no file in {CASES} has {' or '.join(texts)} in its name")
    failed = 0
    for path in wanted:
        print(path.stem)
        failed += case(path)
    if not texts:
        print("the elevator of our own aircraft")
        failed += elevator()
        print("what control systems see late")
        failed += lateness()
    if failed:
        raise Problem(f"{failed} values differ")


if __name__ == "__main__":
    try:
        main()
    except Problem as problem:
        sys.exit(str(problem))
