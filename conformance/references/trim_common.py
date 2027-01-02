"""What trim_with_jsbsim.py and trim_modes.py share: both programs with the aircraft of a case."""

import json
import re
import shutil
import subprocess
from pathlib import Path

import jsbsim

from common import Problem
from with_jsbsim import REPOSITORY, planet

# The ball is so many times larger than the Earth.
LARGE = 1000


def prepare(root, case, folder):
    """Copies an aircraft with its engines and systems into a folder, and edits them."""
    for part in ("engine", "systems", f"aircraft/{case.aircraft}"):
        if (root / part).is_dir():
            shutil.copytree(root / part, folder / part)
    for name, pattern, text in case.edits:
        path = folder / name
        before = path.read_text(encoding="utf-8")
        # A function, so that the text has no marks with a meaning.
        after, count = re.subn(pattern, lambda _, text=text: text, before, count=1, flags=re.DOTALL)
        if not count:
            raise Problem(f"{case.name}: {name} has no {pattern}")
        path.write_text(after, encoding="utf-8")


def ask(question):
    """An answer of crates/rustaerial-analysis/examples/trim.rs."""
    command = ["cargo", "run", "-q", "--locked", "-p", "rustaerial-analysis", "--example", "trim"]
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
        raise Problem(f"{question['file']}: {answer['error']}")
    return answer


def file_of(root, case):
    return str(root / "aircraft" / case.aircraft / f"{case.aircraft}.xml")


def load(root, name, gravity, folder, height, size=LARGE):
    """JSBSim with an aircraft, above a ball with this gravity at this height."""
    jsbsim.FGJSBBase().debug_lvl = 0
    program = jsbsim.FGFDMExec(str(root))
    program.set_debug_level(0)
    program.disable_output()
    program.set_output_path(folder)
    program.load_planet(str(planet(gravity, Path(folder), height, size)), False)
    if not program.load_model(name):
        raise Problem(f"JSBSim does not load {name}")
    return program
