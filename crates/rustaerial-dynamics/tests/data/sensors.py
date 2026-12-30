"""Makes sensors.json, what tests/sensors compares with, or checks it: the readings of
accelerometers and gyroscopes in MuJoCo, and when they arrive.

    python sensors.py --write
    python sensors.py --check

It needs the MuJoCo version of conformance/references/requirements.txt. Run it from
another folder: MuJoCo may write a log file into the current one.

tests/sensors/places.rs and tests/sensors/timing.rs describe the same models by hand.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

INERTIA = 'inertial pos="0.02 -0.01 0.03" mass="1.2" diaginertia="0.01 0.02 0.025"'
SMALL = 'inertial pos="0.05 0 -0.02" mass="0.3" diaginertia="0.002 0.003 0.004"'
SITE = 'site name="{}" pos="0.1 -0.05 0.2" quat="0.5 0.1 -0.7 0.3"'

# Name, bodies, what is measured, joint velocities, joint forces.
PLACES = {
    # The shorter path, with damping that Euler treats as implicit.
    "free": (
        f"""<body pos="0 0 1"><joint type="free" damping="0.3"/>
              <{INERTIA}/><{SITE.format("a")}/></body>""",
        "a",
        [0.5, -1.0, 2.0, 3.0, -4.0, 5.0],
        [1.0, 2.0, 15.0, 0.1, -0.2, 0.3],
    ),
    "tree": (
        f"""<{SITE.format("w")}/>
            <body pos="0 0 1"><freejoint/><{INERTIA}/><{SITE.format("a")}/>
              <body pos="0.3 0 0.1" quat="0.8 0.6 0 0">
                <joint type="hinge" axis="0 1 0" pos="0 0 0.05" damping="0.05"/>
                <joint type="slide" axis="1 0 0" damping="2"/>
                <{SMALL}/><{SITE.format("b")}/>
                <body pos="0 0.2 0">
                  <joint type="ball" pos="0 -0.1 0" damping="0.02"/>
                  <{SMALL}/><{SITE.format("c")}/>
                </body>
              </body>
              <body pos="0 0 0.3"><{SMALL}/><{SITE.format("d")}/></body>
            </body>""",
        "wabcd",
        [0.5, -1.0, 2.0, 3.0, -4.0, 5.0, 6.0, 0.7, -2.0, 1.0, 3.0],
        [1.0, 2.0, 15.0, 0.1, -0.2, 0.3, 0.2, 1.0, 0.01, 0.02, -0.03],
    ),
    # Beyond its limit, so that a constraint and implicit damping act together.
    "limit": (
        f"""<body><joint type="hinge" axis="0 1 0" damping="0.2" limited="true"
                         range="-0.2 0.3"/>
              <{INERTIA}/><{SITE.format("a")}/></body>""",
        "a",
        [2.0],
        [3.0],
    ),
    # A ball that slides on the floor.
    "floor": (
        f"""<geom type="plane" size="1 1 1"/>
            <body pos="0 0 0.099"><freejoint/><{INERTIA}/><geom type="sphere" size="0.1"/>
              <{SITE.format("a")}/></body>""",
        "a",
        [1.0, 0.5, 0.0, 1.0, 2.0, 3.0],
        [0.0] * 6,
    ),
}
INTEGRATORS = ["Euler", "RK4", "implicitfast"]
START = {"limit": 0.35}
STEPS = 5

# A wheel on a spring that turns quickly to and fro. The timestep is a power of two, so that
# the sum of all steps is exact in MuJoCo.
TIMESTEP = 1 / 512
TIMING_STEPS = 60
# In steps: delay, period, phase; then nsample and interp.
TIMING = [
    (0, 0, 0, 0, "zoh"),
    (0, 2.5, 0, 1, "zoh"),
    (0, 2.5, -1.5, 1, "zoh"),
    (0, 4, -4 + 1 / 16, 3, "zoh"),
    (0, 0.4, 0, 2, "zoh"),
    (0, 1, -0.5, 1, "zoh"),
    (0, 0.4, -0.25, 2, "zoh"),
    (3, 1, -0.5, 4, "zoh"),
    (2.5, 0.5, -0.25, 5, "linear"),
    (1, 0, 0, 1, "zoh"),
    (5, 0, 0, 5, "zoh"),
    (5, 0, 0, 12, "zoh"),
    (4.5, 0, 0, 6, "zoh"),
    (0.25, 0, 0, 2, "zoh"),
    (7, 0, 0, 3, "zoh"),
    (7, 3, 0, 8, "zoh"),
    (7, 2.5, -1, 8, "zoh"),
    (1, 6, -2, 8, "zoh"),
    (7, 3, 0, 2, "zoh"),
    (4.5, 0, 0, 8, "linear"),
    (0.5, 0, 0, 3, "linear"),
    (7, 3, 0, 8, "linear"),
    (7.25, 2.5, -1, 8, "linear"),
    (9, 3, 0, 3, "linear"),
    (4.5, 0, 0, 8, "cubic"),
    (0.5, 0, 0, 4, "cubic"),
    (7, 3, 0, 8, "cubic"),
    (7.25, 2.5, -1, 8, "cubic"),
    (11.5, 2, 0, 4, "cubic"),
]


def places(name, integrator):
    bodies, sites, velocities, forces = PLACES[name]
    sensors = "".join(
        f'<accelerometer site="{site}"/><gyro site="{site}"/>' for site in sites
    )
    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><option integrator="{integrator}"/><compiler angle="radian"/>
              <worldbody>{bodies}</worldbody><sensor>{sensors}</sensor></mujoco>"""
    )
    data = mujoco.MjData(model)
    data.qvel[:] = velocities
    data.qfrc_applied[:] = forces
    if name in START:
        data.qpos[0] = START[name]
    rows = []
    for _ in range(STEPS):
        mujoco.mj_step(model, data)
        rows.append(data.sensordata.tolist())
    return rows


def wheel(sensors):
    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><option timestep="{TIMESTEP!r}" gravity="0 0 0"/><worldbody><body>
              <joint type="hinge" axis="0 0 1" stiffness="200"/>
              <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/><site name="s"/>
            </body></worldbody><sensor>{sensors}</sensor></mujoco>"""
    )
    data = mujoco.MjData(model)
    data.qvel[:] = 3.0
    rows = []
    for _ in range(TIMING_STEPS):
        mujoco.mj_step(model, data)
        rows.append(data.sensordata.copy())
    return np.array(rows)


def timing():
    sensors = ""
    for delay, period, phase, samples, interpolation in TIMING:
        sensors += (
            f'<gyro site="s" delay="{delay * TIMESTEP!r}" nsample="{samples}"'
            f' interval="{period * TIMESTEP!r} {phase * TIMESTEP!r}" interp="{interpolation}"/>'
        )
    # Only z turns.
    rows = wheel(sensors)[:, 2::3]
    assert (rows[:, 0] == rows[:, 4]).all()
    # Without a history an interval does nothing, and noise never does.
    other = wheel(
        f'<gyro site="s"/><gyro site="s" interval="{3 * TIMESTEP!r}"/>'
        '<gyro site="s" noise="5"/>'
    )
    assert (other[:, 2] == other[:, 5]).all() and (other[:, 2] == other[:, 8]).all()
    return rows.T.tolist()


def make():
    lines = ['{"timestep": ' + repr(TIMESTEP) + ',\n"timing": [']
    for index, (settings, row) in enumerate(zip(TIMING, timing())):
        case = dict(zip(["delay", "period", "phase", "history", "interpolation"], settings))
        end = "" if index + 1 == len(TIMING) else ","
        lines.append(json.dumps(case | {"readings": row}) + end)
    lines.append('],\n"places": [')
    cases = [(name, integrator) for name in PLACES for integrator in INTEGRATORS]
    for index, (name, integrator) in enumerate(cases):
        case = {"name": name, "integrator": integrator, "rows": places(name, integrator)}
        lines.append(json.dumps(case) + ("" if index + 1 == len(cases) else ","))
    lines.append("]}")
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    store(Path(__file__).with_name("sensors.json"), make)
