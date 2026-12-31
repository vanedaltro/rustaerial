"""Writes hanging.json: what MuJoCo says about hanging.xml, a model that `rustaerial import`
made of the example, with a battery that hangs on a hinge.

--check only compares the file with new results. Needs the packages of
conformance/references/requirements.txt. To make the model again, from this folder:

    cargo run -p rustaerial-cli -- import hanging.import.toml --output . --overwrite

The masses are also compared with numbers that need neither program: those in the settings,
and the volume of the frame from the formulas of the script that draws it.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

FOLDER = Path(__file__).parent
sys.path.insert(0, str(FOLDER.parents[3] / "examples/cad"))
from make_quadcopter import volumes


def results() -> dict:
    model = mujoco.MjModel.from_xml_path(str(FOLDER / "hanging.xml"))
    data = mujoco.MjData(model)
    bodies = {}
    for name in ("hanging", "hook"):
        body = model.body(name)
        axes = np.zeros(9)
        mujoco.mju_quat2Mat(axes, body.iquat)
        axes = axes.reshape(3, 3)
        inertia = axes @ np.diag(body.inertia) @ axes.T
        bodies[name] = {
            "mass": float(body.mass[0]),
            "center": body.ipos.tolist(),
            "inertia": inertia[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]].tolist(),
        }

    # Four motors with 32 g, four propellers with 4 g, and the frame of carbon.
    frame = 1600.0 * volumes()["frame"] * 1e-9
    known = {"hanging": 4 * 0.032 + 4 * 0.004 + frame, "hook": 0.19}
    for name, mass in known.items():
        # The model has nine digits.
        if abs(bodies[name]["mass"] / mass - 1) > 1e-8:
            sys.exit(f"'{name}' weighs {bodies[name]['mass']} kg instead of {mass} kg")

    # Its weight on four motors holds it in the air. It starts 1 m above the floor.
    data.qpos[2] = 1.0
    weight = -model.opt.gravity[2] * model.body_mass.sum()
    data.ctrl[:] = weight / model.nu
    while data.time < 2.0:
        mujoco.mj_step(model, data)
    turned = 2.0 * np.linalg.norm(data.qpos[4:7])
    if abs(data.qpos[2] - 1.0) > 1e-3 or turned > 1e-3:
        sys.exit(f"it does not hover: {data.qpos}")
    return {"bodies": bodies, "hover": weight / model.nu}


def main() -> None:
    file = FOLDER / "hanging.json"
    new = results()
    if sys.argv[1:] != ["--check"]:
        file.write_text(json.dumps(new, indent=2) + "\n", encoding="utf-8")
        return
    old = json.loads(file.read_text(encoding="utf-8"))
    pairs = [("hover", new["hover"], old["hover"])]
    for body, own in new["bodies"].items():
        pairs += [(f"{key} of {body}", own[key], old["bodies"][body][key]) for key in own]
    for what, a, b in pairs:
        if not np.allclose(a, b, rtol=1e-12, atol=1e-15):
            sys.exit(f"{what} differs: {a} instead of {b}")


if __name__ == "__main__":
    main()
