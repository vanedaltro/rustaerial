"""Writes schema.json: the elements and attributes that MuJoCo knows, from the
schema that it prints itself.

    python schema.py --write
    python schema.py --check

It needs the MuJoCo version of conformance/references/requirements.txt. Each key
is an element with those around it. The letter says how often it may occur: `*`
any number of times, `?` at most once, `!` exactly once, and `R` any number of
times with itself inside.
"""

import json
import re
import sys
from pathlib import Path

import mujoco

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store


def elements(schema):
    """Each element with its path, its count and its attributes."""
    found = {}
    path = []
    for line in schema.splitlines():
        # Names are indented by three spaces for each level. The attributes stand
        # behind them, and in as many lines as they need.
        element = re.match(r"((?:   )*)(\S+) \(([*?!R])\)(.*)", line)
        if element:
            indent, name, count, names = element.groups()
            path = [*path[: len(indent) // 3], name]
            found["/".join(path)] = [count]
        else:
            names = line
        if names.strip():
            found["/".join(path)] += names.split()
    return found


def text():
    known = elements(mujoco.mj_printSchema(False, False))
    lines = [f"  {json.dumps(path)}: {json.dumps(' '.join(e))}" for path, e in known.items()]
    origin = {
        "program": "mujoco",
        "version": mujoco.__version__,
        "function": "mj_printSchema",
        "script": "schema.py",
    }
    return f'{{\n"origin": {json.dumps(origin)},\n"elements": {{\n' + ",\n".join(lines) + "\n}\n}\n"


if __name__ == "__main__":
    store(Path(__file__).with_name("schema.json"), text)
