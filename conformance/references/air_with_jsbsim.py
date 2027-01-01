"""Compares air and wind with JSBSim.

    python air_with_jsbsim.py            all cases
    python air_with_jsbsim.py <word>     those with this word in their name

Our test aircraft `brick` flies in both programs, and the script compares names of JSBSim at the
start of a flight or along it. The cases are in the folder air_cases, one file for each topic.
Turbulence is compared by its strength and spectrum, which takes a minute.
This needs the JSBSim version of requirements.txt, and cargo.
"""

import math
import subprocess
import sys
import tempfile
from pathlib import Path

import jsbsim
import numpy as np

from air_cases import gusts, steady, turbulence, weather
from common import Problem, check_versions
from with_jsbsim import FOOT, OWN, REPOSITORY, STATE, ask, our_state, planet

CASES = [*steady.CASES, *weather.CASES, *gusts.CASES]
TURBULENCE = {
    "turbulence of Culp": turbulence.CULP,
    "turbulence by the specification": turbulence.MIL,
    "turbulence by the specification, with other filters": turbulence.TUSTIN,
}

AIRCRAFT = "brick"
RATE = 120
# The ball that JSBSim flies over is so large that it is nearly flat.
LARGE = 1000

# Where each flight begins unless its case says otherwise.
START = {name: 0.0 for name in STATE} | {"ic/theta-rad": 0.1, "ic/psi-true-rad": 0.7}


def start_of(case):
    return START | {f"ic/{name}": value for name, value in case.start.items()}


def fly_jsbsim(case):
    jsbsim.FGJSBBase().debug_lvl = 0
    start = start_of(case)
    with tempfile.TemporaryDirectory() as folder:
        program = jsbsim.FGFDMExec(str(OWN))
        program.set_debug_level(0)
        program.disable_output()
        program.set_output_path(folder)
        ball = planet(case.gravity, Path(folder), start["ic/h-sl-ft"] * FOOT, LARGE)
        program.load_planet(str(ball), False)
        if not program.load_model(AIRCRAFT):
            raise Problem(f"JSBSim does not load {AIRCRAFT}")
        program.set_dt(1 / RATE)
        for path, value in start.items():
            program[path] = value
        program.run_ic()
        for path, value in case.theirs.items():
            program[path] = value
        # What was set takes some calls to get everywhere. Nothing moves until then.
        program.suspend_integration()
        for _ in range(3):
            program.run()
        program.resume_integration()
        for path, value in case.then.items():
            program[path] = value
        rows = [{path: program[path] for path in case.read}]
        if case.seconds:
            for _ in range(case.samples):
                for _ in range(round(case.seconds * RATE / case.samples)):
                    program.run()
                rows.append({path: program[path] for path in case.read})
        return rows


def with_wind(path, elements, folder):
    """Converts an aircraft of JSBSim and adds these elements to its wind. Returns the new file."""
    copy = Path(folder) / "windy.xml"
    command = ["cargo", "run", "-q", "--locked", "-p", "rustaerial-cli", "--", "convert"]
    subprocess.run(
        [*command, str(path), "--to", "plain", "--output", str(copy)],
        cwd=REPOSITORY,
        stdout=subprocess.DEVNULL,
        check=True,
    )
    block, end, rest = copy.read_text(encoding="utf-8").partition("</aerial>")
    if not end:
        raise Problem("the converted aircraft has no aerial block")
    copy.write_text(f"{block}<wind>{elements}</wind>{end}{rest}", encoding="utf-8")
    return str(copy)


def fly_ours(case, body):
    with tempfile.TemporaryDirectory() as folder:
        path = OWN / f"aircraft/{AIRCRAFT}/{AIRCRAFT}.xml"
        file = with_wind(path, case.wind, folder) if case.wind else str(path)
        return answers_of(case, body, file)


def answers_of(case, body, file):
    start = start_of(case)
    changes = {f"{body}/{part}": value for part, value in our_state(start).items()}
    changes |= {"position/h-sl-ft": start["ic/h-sl-ft"], "simulation/timestep": 1 / RATE}
    question = {
        "file": file,
        "set": changes | {"simulation/gravity": [0.0, 0.0, -case.gravity]} | case.ours | case.then,
        "read": list(case.read),
    }
    if not case.seconds:
        return [ask([question])[0]["values"]]
    # The first answer comes after a part of the flight, so the start has its own question.
    steps = round(case.seconds * RATE / case.samples)
    flight = question | {"steps": steps, "samples": case.samples - 1}
    first, rest = ask([question, flight])
    return [first["values"], rest["values"], *rest["rows"]]


def compare(case, body):
    """Prints the largest difference, and returns whether all are small enough."""
    worst, wrong = (0.0, ""), []
    for number, (ours, theirs) in enumerate(
        zip(fly_ours(case, body), fly_jsbsim(case), strict=True)
    ):
        for path, allowed in case.read.items():
            own, other = ours[path], theirs[path]
            if own is None:
                wrong.append(f"{path} has no value here")
                continue
            size = max(abs(own), abs(other))
            apart = abs(own - other) / size if size else 0.0
            # Below this, both stand for zero, but one of them has the rounding of its axes.
            if math.isclose(own, other, abs_tol=1e-12):
                apart = 0.0
            worst = max(worst, (apart, path))
            if not apart <= allowed:
                wrong.append(f"{path} is {own!r} in sample {number}, in JSBSim {other!r}")
    print(f"{case.name}: {len(case.read)} names, largest difference {worst[0]:.1e} {worst[1]}")
    for line in wrong:
        print(f"  WRONG {line}")
    return not wrong


def storm_of_jsbsim(folder, kind, seed):
    """A record of turbulence: a row for each step, with turbulence.NAMES."""
    jsbsim.FGJSBBase().debug_lvl = 0
    program = jsbsim.FGFDMExec(str(folder))
    program.set_debug_level(0)
    program.disable_output()
    program.set_output_path(str(folder))
    # Without gravity, but it cannot be zero.
    program.load_planet(str(planet(1e-9, folder, turbulence.HEIGHT * FOOT, LARGE)), False)
    if not program.load_model("stone"):
        raise Problem("JSBSim does not load the aircraft for turbulence")
    program.set_dt(1 / turbulence.RATE)
    program["ic/h-sl-ft"] = turbulence.HEIGHT
    program["ic/u-fps"] = turbulence.SPEED
    program["simulation/randomseed"] = seed
    program.run_ic()
    program["atmosphere/turb-type"] = kind
    for path, value in turbulence.SETTINGS.items():
        program[path] = value
    rows = np.empty((turbulence.SECONDS * turbulence.RATE, len(turbulence.NAMES)))
    for row in rows:
        program.run()
        row[:] = [program[path] for path in turbulence.NAMES]
    return rows


def our_storm(file, kind, seed):
    start = dict.fromkeys(STATE, 0.0) | {"ic/u-fps": turbulence.SPEED}
    changes = {f"body/stone/{part}": value for part, value in our_state(start).items()}
    changes |= {
        "position/h-sl-ft": turbulence.HEIGHT,
        "simulation/timestep": 1 / turbulence.RATE,
        "simulation/gravity": [0.0, 0.0, 0.0],
        "simulation/seed": seed,
        "atmosphere/turb-type": kind,
    }
    answer = ask(
        [
            {
                "file": file,
                "set": changes | turbulence.SETTINGS,
                "read": turbulence.NAMES,
                "steps": 1,
                "samples": turbulence.SECONDS * turbulence.RATE - 1,
            }
        ]
    )[0]
    rows = [answer["values"], *answer["rows"]]
    return np.array([[row[path] for path in turbulence.NAMES] for row in rows])


def compare_turbulence(name, kind, ready):
    """Prints how much they differ, and returns whether it is no more than chance explains.

    `ready` keeps our records, because two numbers of JSBSim are one model here.
    """
    with tempfile.TemporaryDirectory() as folder:
        folder = Path(folder)
        path = folder / "aircraft/stone/stone.xml"
        path.parent.mkdir(parents=True)
        path.write_text(turbulence.AIRCRAFT, encoding="utf-8")
        file = with_wind(path, turbulence.ELEMENT, folder)
        seeds = range(1, turbulence.RECORDS + 1)
        own = turbulence.MIL if kind == turbulence.TUSTIN else kind
        if own not in ready:
            ready[own] = np.array([our_storm(file, kind, seed) for seed in seeds])
        theirs = np.array([storm_of_jsbsim(folder, kind, seed) for seed in seeds])
    print(f"{name}: {len(seeds)} records of {turbulence.SECONDS} s")
    return turbulence.compare(kind, ready[own], theirs)


def main():
    match sys.argv[1:]:
        case []:
            word = ""
        case [word] if not word.startswith("-"):
            pass
        case _:
            sys.exit(f"usage: python {sys.argv[0]} [<word>]")
    chosen = [case for case in CASES if word in case.name]
    storms = {name: kind for name, kind in TURBULENCE.items() if word in name}
    if not chosen and not storms:
        sys.exit(f"error: no case has '{word}' in its name")
    try:
        check_versions()
        known = ask([{"file": str(OWN / f"aircraft/{AIRCRAFT}/{AIRCRAFT}.xml")}])[0]["values"]
        end = "/angular_velocity"
        body = next(path for path in known if path.endswith(end)).removesuffix(end)
        # Not a generator, so that one run shows everything.
        results = [compare(case, body) for case in chosen]
        ready = {}
        results += [compare_turbulence(name, kind, ready) for name, kind in storms.items()]
    except Problem as problem:
        sys.exit(f"error: {problem}")
    if not all(results):
        sys.exit(1)


if __name__ == "__main__":
    main()
