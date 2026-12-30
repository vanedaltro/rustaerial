"""Lets MuJoCo load the portable files in tests/models/aerial and save them again
into tests/aerial/saved, or checks that the files there are what it saves. A test
then looks whether the aerial block survived.

    python saved.py --write
    python saved.py --check

It needs the MuJoCo version of conformance/references/requirements.txt.
"""

import sys
from pathlib import Path

import mujoco

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

TESTS = Path(__file__).resolve().parents[1]


def saved(path):
    spec = mujoco.MjSpec.from_file(str(path))
    spec.compile()
    return spec.to_xml()


def main():
    for path in sorted((TESTS / "models/aerial").glob("*.xml")):
        store(TESTS / "aerial/saved" / path.name, lambda path=path: saved(path))


if __name__ == "__main__":
    main()
