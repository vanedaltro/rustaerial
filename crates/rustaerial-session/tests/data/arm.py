"""Writes arm.json: how the hand of arm.xml moves in MuJoCo.

--check only compares the file with new results. Needs the packages of
conformance/references/requirements.txt.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

FOLDER = Path(__file__).parent


def results() -> dict[str, list[float]]:
    model = mujoco.MjModel.from_xml_path(str(FOLDER / "arm.xml"))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    body = model.body("hand").id

    def velocity(local: int) -> np.ndarray:
        """Turning, then the speed of the origin of the body."""
        result = np.zeros(6)
        kind = mujoco.mjtObj.mjOBJ_XBODY
        mujoco.mj_objectVelocity(model, data, kind, body, result, local)
        return result

    return {
        "position": data.xpos[body].tolist(),
        "attitude": data.xquat[body].tolist(),
        "velocity": velocity(0)[3:].tolist(),
        "angular_velocity": velocity(1)[:3].tolist(),
    }


def main() -> None:
    file = FOLDER / "arm.json"
    new = results()
    if sys.argv[1:] != ["--check"]:
        file.write_text(json.dumps(new, indent=2) + "\n", encoding="utf-8")
        return
    old = json.loads(file.read_text(encoding="utf-8"))
    for name, numbers in new.items():
        if not np.allclose(numbers, old[name], rtol=0, atol=1e-12):
            sys.exit(f"{name} differs: {numbers} instead of {old[name]}")


if __name__ == "__main__":
    main()
