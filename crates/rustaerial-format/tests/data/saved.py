"""Lets MuJoCo load the portable files in tests/models/aerial and save them again
into tests/aerial/saved, or checks that the files there are what it saves. A test
then looks whether the aerial block survived.

It also lets MuJoCo fly examples/quadrotor.xml: its motors must carry it there as our
rotors do here, see tests/format/rotors.rs.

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


def fly():
    """Hovers for five seconds with a quarter of the weight on each motor."""
    path = TESTS.parents[2] / "examples/quadrotor.xml"
    model = mujoco.MjModel.from_xml_path(str(path))
    data = mujoco.MjData(model)
    data.ctrl[:] = -model.body_mass.sum() * model.opt.gravity[2] / model.nu
    start = data.qpos[2]
    for _ in range(round(5 / model.opt.timestep)):
        mujoco.mj_step(model, data)
        # The limit of the specification.
        if not abs(data.qpos[2] - start) < 1e-3:
            sys.exit(f"{path.name} does not hover: height {data.qpos[2]} at {data.time} s")


def main():
    for path in sorted((TESTS / "models/aerial").glob("*.xml")):
        store(TESTS / "aerial/saved" / path.name, lambda path=path: saved(path))
    fly()


if __name__ == "__main__":
    main()
