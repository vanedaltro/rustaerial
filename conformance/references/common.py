"""What the scripts that run the reference programs share.

Besides those in this folder, these are the scripts in crates/*/tests/data.
"""

import hashlib
import importlib.metadata
import json
import math
import os
import re
import sys
import tomllib
from pathlib import Path

REQUIREMENTS = Path(__file__).resolve().with_name("requirements.txt")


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
            + "\nMake a virtual environment and run the script with its Python:\n"
            + "  python -m venv .venv\n"
            + f'  {python} -m pip install -r "{REQUIREMENTS}"'
        )


def store(path, make, tolerance=lambda line: 1e-6):
    """The main program of a script that makes one text file.

    With --write it writes what make() returns, with --check it compares that with
    the stored file. tolerance(line) says how much the numbers of a line can differ on
    another machine.
    """
    if sys.argv[1:] not in (["--write"], ["--check"]):
        sys.exit(f"usage: python {sys.argv[0]} --write | --check")
    try:
        check_versions()
    except Problem as problem:
        sys.exit(f"error: {problem}")
    text = make()
    if sys.argv[1] == "--write":
        path.write_text(text, encoding="utf-8", newline="\n")
        return
    old, new = path.read_text(encoding="utf-8").splitlines(), text.splitlines()
    if len(old) != len(new):
        sys.exit(f"{path.name} has {len(old)} lines instead of {len(new)}")
    differences = [
        f"line {number} of {path} differs\n  stored {a[:2000]}\n  now    {b[:2000]}"
        for number, (a, b) in enumerate(zip(old, new), 1)
        if not lines_agree(a, b, tolerance(a))
    ]
    if differences:
        sys.exit("\n".join(differences))
    print(f"{path.name} is up to date")


def lines_agree(old, new, tolerance=1e-6):
    """Whether two lines are the same, apart from rounding on another machine."""
    # The separators stay in the lists, so that these are compared too.
    old, new = re.split(r"([ ,\[\]{}])", old), re.split(r"([ ,\[\]{}])", new)
    if len(old) != len(new):
        return False
    for a, b in zip(old, new):
        try:
            if not math.isclose(float(a), float(b), rel_tol=1e-6, abs_tol=tolerance):
                return False
        except ValueError:
            if a != b:
                return False
    return True


def read_toml(path):
    try:
        with open(path, "rb") as file:
            return tomllib.load(file)
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise Problem(f"{path}: {error}") from error


def read_json(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as error:
        raise Problem(f"{path}: {error}") from error


def write_text(path, lines):
    path.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def hashes(case, files):
    """The name and SHA-256 of each file, named as seen from the case folder."""
    try:
        return [
            {"file": name, "sha256": hashlib.sha256((case / name).read_bytes()).hexdigest()}
            for name in files
        ]
    except OSError as error:
        raise Problem(str(error)) from error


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


ATTITUDE = ".attitude"


def columns(signals):
    """The CSV columns of the signals. An attitude has four."""
    names = []
    for signal in signals:
        parts = [f".{part}" for part in "wxyz"] if signal.endswith(ATTITUDE) else [""]
        names += [signal + part for part in parts]
    return names


def pairs(signals, old, new):
    """For each signal its old and new value, from two rows without the time.

    For an attitude these are 0 and the angle between the two, because q and -q
    are the same attitude and single elements say little.
    """
    found = {}
    old, new = iter(old), iter(new)
    for signal in signals:
        if not signal.endswith(ATTITUDE):
            found[signal] = next(old), next(new)
            continue
        (aw, ax, ay, az), (bw, bx, by, bz) = (
            [next(row) for _ in range(4)] for row in (old, new)
        )
        turn = math.hypot(
            aw * bx - ax * bw - ay * bz + az * by,
            aw * by + ax * bz - ay * bw - az * bx,
            aw * bz - ax * by + ay * bx - az * bw,
        )
        same = abs(aw * bw + ax * bx + ay * by + az * bz)
        found[signal] = 0.0, 2.0 * math.atan2(turn, same)
    return found
