"""Makes cameras.txt, or checks it: where MuJoCo has the cameras and lights of a model.

    python cameras.py --write
    python cameras.py --check

It needs the MuJoCo version of conformance/references/requirements.txt.
"""

import sys
from pathlib import Path

import mujoco

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

FOLDER = Path(__file__).resolve().parent
HEADER = f"""\
# Where MuJoCo {mujoco.__version__} has the cameras and lights of cameras.xml. Do not edit.
# Made by cameras.py. SI units. One item per line:
#   positions: qpos, for what follows
#   camera <number> <position 3> <axes by rows 9>
#   light <number> <position 3> <direction 3>
"""
POSITIONS = [
    None,
    [0.3, -0.4, 2.0, 0.8, 0.3, -0.4, 0.2, 0.9, -0.5],
    [-3.0, 1.0, 0.5, 0.1, -0.7, 0.2, 0.6, -1.2, 0.7],
    # Right above the origin, which some cameras look at.
    [0.0, 0.0, 3.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
]


def numbers(values):
    return " ".join(f"{value:.15g}" for value in values)


def make():
    lines = []
    model = mujoco.MjModel.from_xml_path(str(FOLDER / "cameras.xml"))
    data = mujoco.MjData(model)
    for positions in POSITIONS:
        if positions is not None:
            data.qpos[:] = positions
        mujoco.mj_normalizeQuat(model, data.qpos)
        mujoco.mj_forward(model, data)
        lines.append(f"positions {numbers(data.qpos)}")
        for camera in range(model.ncam):
            values = [*data.cam_xpos[camera], *data.cam_xmat[camera]]
            lines.append(f"camera {camera} {numbers(values)}")
        for light in range(model.nlight):
            values = [*data.light_xpos[light], *data.light_xdir[light]]
            lines.append(f"light {light} {numbers(values)}")
    return HEADER + "\n".join(lines) + "\n"


if __name__ == "__main__":
    store(FOLDER / "cameras.txt", make)
