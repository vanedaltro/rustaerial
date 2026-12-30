"""Makes the reference files of the comparison cases, or checks them.

    python generate.py --check [case ...]   make them again and compare
    python generate.py --write [case ...]   replace the stored files
    python generate.py --growth [case ...]  show how fast small errors grow

For each [[reference]] in cases/<case>/case.toml this runs the program on our
own input files, <program>.xml (the model) and <program>.toml (how to run it).
The signals are the ones that the reference has a tolerance for. For a case that
tests our engine, it first exports MuJoCo's compiled model to model.json. Cases with
a propeller.toml or rotors.toml use those files instead; ../README.md explains them.
"""

import argparse
import csv
import importlib.metadata
import json
import math
import os
import sys
import tempfile
from pathlib import Path

if sys.version_info < (3, 12):
    sys.exit("generate.py needs Python 3.12 or newer, because the pinned numpy does")

# Only after the version check, because older versions have no tomllib.
from common import (
    Problem,
    check_versions,
    columns,
    hashes,
    pairs,
    read_json,
    read_toml,
    sample,
    write_text,
)

HERE = Path(__file__).resolve().parent
CASES = HERE.parent / "cases"
FOOT = 0.3048  # metres, exact by definition


def run_mujoco(case, signals):
    from with_mujoco import Case

    loaded = Case(case)
    return *loaded.results(signals), loaded.inputs()


def run_exact(case, signals):
    """The exact solution, for the model that our engine gets."""
    import exact

    rows = exact.results(case, signals)
    files = ["exact.toml", "model.json", "../../references/exact.py"]
    return rows, "none, exact solution", None, hashes(case, files)


# JSBSim has one vehicle, called "body" here, and uses feet with z down.
JSBSIM_SIGNALS = {
    "body.z": ("position/h-sl-ft", FOOT),
    "body.vz": ("velocities/v-down-fps", -FOOT),
}
# The integrators that JSBSim selects by number.
JSBSIM_INTEGRATORS = {
    1: "Euler",
    2: "trapezoidal",
    3: "Adams-Bashforth 2",
    4: "Adams-Bashforth 3",
    5: "Adams-Bashforth 4",
}


def run_jsbsim(case, signals):
    # Read by JSBSim when it starts; keeps its banner out of our messages.
    os.environ["JSBSIM_DEBUG"] = "0"
    if (case / "propeller.toml").exists():
        import propeller

        rows, step = propeller.jsbsim_results(case, signals)
        files = ["propeller.toml", "../../references/propeller.py"]
        return rows, "none, steady propeller", step, hashes(case, files)

    run = read_toml(case / "jsbsim.toml")
    import jsbsim

    for signal in signals:
        if signal not in JSBSIM_SIGNALS:
            raise Problem(f"no JSBSim reading for signal {signal!r}")

    fdm = jsbsim.FGFDMExec(str(case))
    fdm.set_debug_level(0)
    folder = str(case)
    if not fdm.load_model_with_paths("jsbsim", folder, folder, folder, False):
        raise Problem(f"JSBSim could not load {case / 'jsbsim.xml'}")
    step = run["step"]
    fdm.set_dt(step)
    for name, value in run["initial"].items():
        # JSBSim would accept a misspelled name and ignore it.
        if not fdm.get_property_manager().hasNode(name):
            raise Problem(f"JSBSim has no property {name!r}")
        fdm[name] = value
    if not fdm.run_ic():
        raise Problem("JSBSim rejected the initial conditions")

    def read():
        values = (fdm[name] * scale for name, scale in map(JSBSIM_SIGNALS.get, signals))
        return [fdm.get_sim_time(), *values]

    rows = sample(run, step, fdm.run, read)
    position, velocity = (
        JSBSIM_INTEGRATORS[int(fdm[f"simulation/integrator/{part}/translational"])]
        for part in ("position", "rate")
    )
    return rows, f"{position} for position, {velocity} for velocity", step, hashes(
        case, ["jsbsim.toml", "jsbsim.xml"]
    )


def run_motor(case, signals):
    """The motors in rotors.toml, solved in much smaller steps than ours."""
    import motor

    rotors = read_toml(case / "case.toml")["subject"]["rotors"]
    files = [rotors, "motor.toml", "model.json"]
    rows = motor.results(case, signals)
    return rows, "Runge-Kutta 4", motor.STEP, hashes(
        case, [*files, "../../references/motor.py"]
    )


def run_uiuc(case, signals):
    """The measurements of a propeller that are stored with the case."""
    import propeller

    rows = propeller.measured_results(case, signals)
    files = ["propeller.toml", "uiuc.toml", "../../references/propeller.py"]
    return rows, "none, measured", None, hashes(case, files)


PROGRAMS = {
    "mujoco": run_mujoco,
    "jsbsim": run_jsbsim,
    "exact": run_exact,
    "motor": run_motor,
    "uiuc": run_uiuc,
}


def version_of(program):
    if program == "exact":
        return f"with numpy {importlib.metadata.version('numpy')}"
    if program == "motor":
        return "without packages"
    if program == "uiuc":
        return "volume 1, 3 February 2015"
    return importlib.metadata.version(program)


def generate(case, reference, folder):
    """Runs one reference program and writes the results and their origin."""
    program = reference["program"]
    if program not in PROGRAMS:
        raise Problem(f"unknown program {program!r}")
    signals = list(reference["tolerance"])
    rows, integrator, step, inputs = PROGRAMS[program](case, signals)
    if not all(math.isfinite(value) for row in rows for value in row):
        raise Problem(f"{program} gave a value that is not finite")

    # 17 digits give back the same double. Adding 0.0 turns -0 into 0.
    lines = [",".join(["time", *columns(signals)])]
    lines += [",".join(format(float(value) + 0.0, ".17g") for value in row) for row in rows]
    result = folder / reference["file"]
    write_text(result, lines)

    origin = [
        "# Written by generate.py. Do not edit.",
        f'program = "{program}"',
        f'version = "{version_of(program)}"',
        'script = "conformance/references/generate.py"',
        f'integrator = "{integrator}"',
        *([] if step is None else [f"step = {float(step)!r}"]),
        f"samples = {len(rows)}",
    ]
    for entry in inputs:
        origin += ["", "[[input]]", f'file = "{entry["file"]}"', f'sha256 = "{entry["sha256"]}"']
    write_text(result.with_suffix(".toml"), origin)


def read_results(path):
    try:
        with open(path, encoding="utf-8", newline="") as file:
            header, *rows = csv.reader(file)
            values = [[float(cell) for cell in row] for row in rows]
    except (OSError, ValueError) as error:
        raise Problem(f"{path}: {error}") from error
    if any(len(row) != len(header) for row in values):
        raise Problem(f"{path}: a row and the header differ in length")
    if not all(math.isfinite(value) for row in values for value in row):
        raise Problem(f"{path}: a value is not finite")
    return header, values


def differences(stored_folder, new_folder, reference):
    """Describes how the stored files differ from the new ones.

    Compares numbers, not text: the last digits may differ between platforms.
    """
    found = []
    name = Path(reference["file"])
    program = reference["program"]

    stored = read_toml((stored_folder / name).with_suffix(".toml"))
    new = read_toml((new_folder / name).with_suffix(".toml"))
    old_hashes, new_hashes = (
        {entry["file"]: entry["sha256"] for entry in origin.pop("input", [])}
        for origin in (stored, new)
    )
    for file in sorted(old_hashes.keys() | new_hashes.keys()):
        if old_hashes.get(file) != new_hashes.get(file):
            found.append(f"{file} is not the file that the stored reference was made from")
    for key in sorted(stored.keys() | new.keys()):
        if stored.get(key) != new.get(key):
            found.append(
                f"{program} origin, {key}: stored {stored.get(key)}, now {new.get(key)}"
            )

    header, stored_rows = read_results(stored_folder / name)
    new_header, new_rows = read_results(new_folder / name)
    if header != new_header or len(stored_rows) != len(new_rows):
        found.append(
            f"{name}: stored {len(stored_rows)} samples of {header}, "
            f"now {len(new_rows)} samples of {new_header}"
        )
        return found

    for old, new in zip(stored_rows, new_rows):
        if abs(new[0] - old[0]) > 1e-9:
            found.append(f"{name}: stored time {old[0]} s, now {new[0]} s")
            return found

    signals = list(reference["tolerance"])
    outside = {}
    for old, new in zip(stored_rows, new_rows):
        for signal, (before, now) in pairs(signals, old[1:], new[1:]).items():
            tolerance = reference["tolerance"][signal]
            allowed = tolerance["absolute"] + tolerance["relative"] * abs(before)
            if abs(now - before) > allowed:
                entry = abs(now - before), allowed, old[0], before, now
                outside.setdefault(signal, []).append(entry)
    for signal, entries in outside.items():
        difference, allowed, time, before, now = max(entries)
        found.append(
            f"{signal} from {program} at {time} s: stored {before!r}, now {now!r}, "
            f"difference {difference:.3g} is over the tolerance {allowed:.3g} "
            f"({len(entries)} of {len(new_rows)} samples are)"
        )
    return found


def update_model(case, write):
    """Writes model.json, or describes how the stored one differs."""
    from with_mujoco import Case, model_differences

    text = Case(case).export()
    path = case / "model.json"
    if write:
        write_text(path, [text])
        return []
    return model_differences(read_json(path), json.loads(text))


def show_growth(name, case, signals):
    """Prints how a small change of the start grows, and what rounding does then.

    The estimate of rounding: each step makes an error of up to 4 units in the
    last place of the largest number, in both programs, and each grows as
    much as a change of the start does.
    """
    from with_mujoco import Case

    growth, largest, steps = Case(case).growth(signals)
    quarter = (len(growth) - 1) / 4
    marks = [growth[round(quarter * part)] for part in range(1, 5)]
    print(f"{name}: {steps} steps, largest number {largest:.3g}")
    print("  growth at 1/4, 1/2, 3/4 and the end; the largest; rounding of two programs")
    for signal in signals:
        most = max(row[signal] for row in growth)
        rounding = 2 * steps * 4 * sys.float_info.epsilon * largest * most
        parts = "".join(f"{row[signal]:9.3g}" for row in marks)
        print(f"  {signal:20}{parts}  {most:9.3g}  {rounding:.2g}")


def main():
    parser = argparse.ArgumentParser(description="Makes or checks the reference files.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="make them again and compare")
    mode.add_argument("--write", action="store_true", help="replace the stored files")
    mode.add_argument("--growth", action="store_true", help="show how fast errors grow")
    parser.add_argument("case", nargs="*", help="only these cases (default: all)")
    arguments = parser.parse_args()

    check_versions()
    known = sorted(path.parent.name for path in CASES.glob("*/case.toml"))
    unknown = set(arguments.case) - set(known)
    if unknown or not known:
        raise Problem(f"no such case: {', '.join(sorted(unknown)) or CASES}")

    failed = False

    def attempt(label, done, action):
        """Runs one action and prints what it found."""
        nonlocal failed
        try:
            found = action()
        except Problem as problem:
            found = [str(problem)]
        except KeyError as error:
            found = [f"missing entry {error}"]
        for line in found:
            print(f"{label}: {line}", file=sys.stderr)
        failed = failed or bool(found)
        if not found:
            print(f"{label}: {done}")

    for name in arguments.case or known:
        case = CASES / name
        content = read_toml(case / "case.toml")
        references = content.get("reference", [])
        is_engine = content.get("subject", {}).get("kind") == "engine"
        if arguments.growth:
            if is_engine and any(entry.get("program") == "mujoco" for entry in references):
                show_growth(name, case, content["subject"]["signals"])
            continue
        done = "written" if arguments.write else "agrees"
        # First, because the exact solution reads it.
        if is_engine:
            attempt(f"{name}: model", done, lambda: update_model(case, arguments.write))
        for reference in references:

            def make():
                if arguments.write:
                    generate(case, reference, case)
                    return []
                with tempfile.TemporaryDirectory() as folder:
                    generate(case, reference, Path(folder))
                    return differences(case, Path(folder), reference)

            attempt(f"{name}: {reference.get('program')}", done, make)
    return 1 if failed else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Problem as problem:
        sys.exit(f"error: {problem}")
