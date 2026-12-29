"""Makes the reference files of the comparison cases, or checks them.

    python generate.py --check [case ...]   make them again and compare
    python generate.py --write [case ...]   replace the stored files

For each [[reference]] in cases/<case>/case.toml this runs the program on our
own input files, <program>.xml (the model) and <program>.toml (how to run it).
The signals are the ones that the reference has a tolerance for.
"""

import argparse
import csv
import hashlib
import importlib.metadata
import math
import os
import sys
import tempfile
from pathlib import Path

if sys.version_info < (3, 12):
    sys.exit("generate.py needs Python 3.12 or newer, because the pinned numpy does")

import tomllib

HERE = Path(__file__).resolve().parent
CASES = HERE.parent / "cases"
REQUIREMENTS = HERE / "requirements.txt"
FOOT = 0.3048  # metres, exact by definition


class Problem(Exception):
    """Something the user has to fix; shown without a traceback."""


def check_versions():
    """Refuses to run with other versions than the pinned ones."""
    wrong = []
    for line in REQUIREMENTS.read_text(encoding="utf-8").splitlines():
        line = line.partition("#")[0].strip()
        if not line:
            continue
        name, _, wanted = line.partition("==")
        try:
            found = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            found = "nothing"
        if found != wanted:
            wrong.append(f"  {name}: needs {wanted}, found {found}")
    if wrong:
        python = r".venv\Scripts\python" if os.name == "nt" else ".venv/bin/python"
        raise Problem(
            "the installed packages differ from requirements.txt:\n"
            + "\n".join(wrong)
            + "\nMake a virtual environment and use its Python:\n"
            + "  python -m venv .venv\n"
            + f'  {python} -m pip install -r "{REQUIREMENTS}"\n'
            + f'  {python} "{HERE / "generate.py"}" --check'
        )


def whole_steps(seconds, step, what):
    """The number of steps in a time span, which must come out whole."""
    count = round(seconds / step)
    if count < 1 or not math.isclose(count * step, seconds, rel_tol=1e-12):
        raise Problem(f"{what} of {seconds} s is not a whole number of {step} s steps")
    return count


def sample(run, step, advance, read):
    """Calls read() at the start and then after every sample interval."""
    interval = whole_steps(run["sample_interval"], step, "sample_interval")
    samples = whole_steps(run["duration"], run["sample_interval"], "duration")
    rows = [read()]
    for _ in range(samples):
        for _ in range(interval):
            advance()
        rows.append(read())
    return rows


def run_mujoco(case, run, signals):
    """Signals are named <body>.<x|y|z|vx|vy|vz>, in world axes."""
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(case / "mujoco.xml"))
    data = mujoco.MjData(model)

    def reader(signal):
        body, _, quantity = signal.rpartition(".")
        joint = model.body(body).jntadr[0]
        if joint < 0 or model.jnt_type[joint] != mujoco.mjtJoint.mjJNT_FREE:
            raise Problem(f"body {body!r} has no free joint")
        if quantity in ("x", "y", "z"):
            index = model.jnt_qposadr[joint] + "xyz".index(quantity)
            return lambda: data.qpos[index]
        if quantity in ("vx", "vy", "vz"):
            index = model.jnt_dofadr[joint] + "xyz".index(quantity[1])
            return lambda: data.qvel[index]
        raise Problem(f"no MuJoCo reading for signal {signal!r}")

    readers = [reader(signal) for signal in signals]
    step = model.opt.timestep
    rows = sample(
        run,
        step,
        lambda: mujoco.mj_step(model, data),
        lambda: [data.time, *(read() for read in readers)],
    )
    integrator = mujoco.mjtIntegrator(model.opt.integrator).name.removeprefix("mjINT_")
    return rows, integrator, step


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


def run_jsbsim(case, run, signals):
    # Read by JSBSim when it starts; keeps its banner out of our messages.
    os.environ["JSBSIM_DEBUG"] = "0"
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
    return rows, f"{position} for position, {velocity} for velocity", step


PROGRAMS = {"mujoco": run_mujoco, "jsbsim": run_jsbsim}


def read_toml(path):
    try:
        with open(path, "rb") as file:
            return tomllib.load(file)
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise Problem(f"{path}: {error}") from error


def generate(case, reference, folder):
    """Runs one reference program and writes the results and their origin."""
    program = reference["program"]
    if program not in PROGRAMS:
        raise Problem(f"unknown program {program!r}")
    signals = list(reference["tolerance"])
    run = read_toml(case / f"{program}.toml")
    rows, integrator, step = PROGRAMS[program](case, run, signals)
    if not all(math.isfinite(value) for row in rows for value in row):
        raise Problem(f"{program} gave a value that is not finite")

    # 17 digits give back the same double. Adding 0.0 turns -0 into 0.
    lines = [",".join(["time", *signals])]
    lines += [",".join(format(float(value) + 0.0, ".17g") for value in row) for row in rows]
    result = folder / reference["file"]
    write_text(result, lines)

    origin = [
        "# Written by generate.py. Do not edit.",
        f'program = "{program}"',
        f'version = "{importlib.metadata.version(program)}"',
        'script = "conformance/references/generate.py"',
        f'integrator = "{integrator}"',
        f"step = {float(step)!r}",
        f"samples = {len(rows)}",
    ]
    for path in sorted(case.glob(f"{program}.*")):
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        origin += ["", "[[input]]", f'file = "{path.name}"', f'sha256 = "{digest}"']
    write_text(result.with_suffix(".toml"), origin)


def write_text(path, lines):
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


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

    for column, signal in enumerate(header[1:], start=1):
        tolerance = reference["tolerance"][signal]
        outside = []
        for old, new in zip(stored_rows, new_rows):
            difference = abs(new[column] - old[column])
            allowed = tolerance["absolute"] + tolerance["relative"] * abs(old[column])
            if difference > allowed:
                outside.append((difference, allowed, old, new))
        if outside:
            difference, allowed, old, new = max(outside, key=lambda entry: entry[0])
            found.append(
                f"{signal} from {program} at {old[0]} s: stored {old[column]!r}, "
                f"now {new[column]!r}, difference {difference:.3g} is over the "
                f"tolerance {allowed:.3g} ({len(outside)} of {len(new_rows)} samples are)"
            )
    return found


def main():
    parser = argparse.ArgumentParser(description="Makes or checks the reference files.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="make them again and compare")
    mode.add_argument("--write", action="store_true", help="replace the stored files")
    parser.add_argument("case", nargs="*", help="only these cases (default: all)")
    arguments = parser.parse_args()

    check_versions()
    known = sorted(path.parent.name for path in CASES.glob("*/case.toml"))
    unknown = set(arguments.case) - set(known)
    if unknown or not known:
        raise Problem(f"no such case: {', '.join(sorted(unknown)) or CASES}")

    failed = False
    for name in arguments.case or known:
        case = CASES / name
        for reference in read_toml(case / "case.toml").get("reference", []):
            label = f"{name}: {reference.get('program')}"
            try:
                if arguments.write:
                    generate(case, reference, case)
                    print(f"{label}: written")
                    continue
                with tempfile.TemporaryDirectory() as folder:
                    generate(case, reference, Path(folder))
                    found = differences(case, Path(folder), reference)
            except Problem as problem:
                found = [str(problem)]
            except KeyError as error:
                found = [f"missing entry {error}"]
            for line in found:
                print(f"{name}: {line}", file=sys.stderr)
            failed = failed or bool(found)
            if not found:
                print(f"{label}: agrees")
    return 1 if failed else 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Problem as problem:
        sys.exit(f"error: {problem}")
