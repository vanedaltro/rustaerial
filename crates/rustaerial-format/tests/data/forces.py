"""What the scripts share that compare forces and motion with MuJoCo: equality.py, and those of
other parts of add-aerial-manipulation. tests/format/forces.rs reads what they store.

A script has a table of cases and calls `store_cases`. Run it from another folder: MuJoCo may
write a log file into the current one.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

# The search of both programs then ends only with rounding.
EXACT = 'iterations="1000" tolerance="0" ls_iterations="200" ls_tolerance="1e-10"'
STEPS = 100


def lines(values):
    """One case in each line, so that a change is easy to see."""
    body = ",\n".join(f"{json.dumps(name)}: {json.dumps(value)}" for name, value in values.items())
    return "{\n" + body + "\n}\n"


def moved(model, seed, turn=0.3, speed=0.5):
    """A start near the reference pose, which is the same on all machines."""
    random = np.random.RandomState(seed)
    positions = model.qpos0.copy()
    mujoco.mj_integratePos(model, positions, random.uniform(-turn, turn, model.nv), 1.0)
    return positions, random.uniform(-speed, speed, model.nv)


def record(xml, seed=1, turn=0.3, speed=0.5, controls=(), activations=(), switches=(),
           steps=STEPS, program=mujoco):
    """The forces at the start and the state after some steps. `switches` has the number of a
    step, of an equality, and whether it holds from then on. `program` has the functions
    `mj_forward` and `mj_step`."""
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    data.qpos[:], data.qvel[:] = moved(model, seed, turn, speed)
    data.ctrl[:] = controls if len(controls) else 0
    data.act[:] = activations if len(activations) else 0
    start = {
        "positions": data.qpos.tolist(),
        "velocities": data.qvel.tolist(),
        "controls": data.ctrl.tolist(),
        "activations": data.act.tolist(),
    }
    program.mj_forward(model, data)
    result = {
        "xml": xml,
        "start": start,
        "switches": [list(switch) for switch in switches],
        "accelerations": data.qacc.tolist(),
        "constraint_forces": data.qfrc_constraint.tolist(),
        "actuator_forces": data.qfrc_actuator.tolist(),
        "tendon_lengths": data.ten_length.tolist(),
    }
    for step in range(steps):
        for at, equality, holds in switches:
            if at == step:
                data.eq_active[equality] = holds
        program.mj_step(model, data)
    # MuJoCo starts anew when a simulation is unstable, and only counts that.
    if any(warning.number for warning in data.warning):
        sys.exit(f"this case is unstable: {xml}")
    result["steps"] = steps
    result["end"] = {
        "positions": data.qpos.tolist(),
        "velocities": data.qvel.tolist(),
        "activations": data.act.tolist(),
        # Those of the start of the last step.
        "sensors": data.sensordata.tolist(),
    }
    return result


def store_cases(path, cases):
    """Writes or checks a file with the results of all cases: for each name, the arguments of
    `record`."""
    path.parent.mkdir(exist_ok=True)
    store(path, lambda: lines({name: record(**case) for name, case in cases.items()}))
