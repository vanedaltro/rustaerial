"""Makes flight/recorded.json, which tests/format/sensors.rs compares with, or checks it:
what the sensors of flight/quadrotor.xml show in MuJoCo during a flight. The drone takes
off, flies a curve, falls when its motors stop, and lies on the floor at the end.

    python flight.py --write
    python flight.py --check

A small controller flies the drone. Only its commands are stored, so that both programs
get exactly the same ones. The check flies with the stored commands.

It needs the MuJoCo version of conformance/references/requirements.txt. Run it from
another folder: MuJoCo may write a log file into the current one.
"""

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

FOLDER = Path(__file__).resolve().parents[1] / "flight"
OUTPUT = FOLDER / "recorded.json"

STEPS = 2000
# The motors stop after this step.
OFF = 1500
# Steps for which a command stays the same.
HOLD = 5
# Steps from one stored reading to the next. It is no multiple of HOLD, so that readings
# are compared at all times between two commands.
EVERY = 23


def command(step, data):
    """What the motors, the gimbal and the gripper have to do now."""
    time = data.time
    other = [0.4 * np.sin(5 * time), 0.8 * np.sin(4 * time)]
    if step >= OFF:
        return [0.0] * 4 + other
    wanted = np.array([0.8 * np.sin(1.5 * time), 0.6 * (1 - np.cos(1.5 * time)), 0.3 + 0.4 * time])
    position, velocity = data.qpos[:3], data.qvel[:3]
    acceleration = 4 * (wanted - position) - 3 * velocity
    turned = np.zeros(9)
    mujoco.mju_quat2Mat(turned, data.qpos[3:7])
    turned = turned.reshape(3, 3)
    roll, pitch = turned[2, 1], -turned[2, 0]
    yaw = np.arctan2(turned[1, 0], turned[0, 0])
    ahead = np.cos(yaw) * acceleration[0] + np.sin(yaw) * acceleration[1]
    left = -np.sin(yaw) * acceleration[0] + np.cos(yaw) * acceleration[1]
    tilt = np.clip([ahead / 9.81, -left / 9.81], -0.35, 0.35)
    angles = np.array([tilt[1] - roll, tilt[0] - pitch, 0.5 * time - yaw])
    moment = np.array([1.5, 1.5, 0.3]) * angles - np.array([0.2, 0.2, 0.1]) * data.qvel[3:6]
    thrust = 1.18 * (9.81 + acceleration[2]) / 4
    arm = moment / np.array([0.6, 0.6, 0.064])
    motors = [
        thrust + arm[0] - arm[1] + arm[2],
        thrust + arm[0] + arm[1] - arm[2],
        thrust - arm[0] + arm[1] + arm[2],
        thrust - arm[0] - arm[1] - arm[2],
    ]
    return [float(np.clip(motor, 0, 8)) for motor in motors] + other


def lines(rows):
    return ",\n".join(f"  {json.dumps(row)}" for row in rows)


def flight():
    model = mujoco.MjModel.from_xml_path(str(FOLDER / "quadrotor.xml"))
    data = mujoco.MjData(model)
    commands = None
    if sys.argv[1:] == ["--check"]:
        commands = json.loads(OUTPUT.read_text(encoding="utf-8"))["commands"]
    flown, readings = [], []
    for step in range(STEPS):
        if step % HOLD == 0:
            new = commands[step // HOLD] if commands else [round(float(v), 4) for v in command(step, data)]
            flown.append(new)
            data.ctrl[:] = new
        mujoco.mj_step(model, data)
        if (step + 1) % EVERY == 0:
            readings.append(data.sensordata.tolist())
    return (
        f'{{\n"hold": {HOLD},\n"every": {EVERY},\n'
        f'"commands": [\n{lines(flown)}\n],\n"readings": [\n{lines(readings)}\n]\n}}\n'
    )


if __name__ == "__main__":
    store(OUTPUT, flight)
