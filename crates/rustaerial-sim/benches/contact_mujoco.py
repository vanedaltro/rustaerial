"""How long MuJoCo needs for the landing and the pile of boxes of stepping.rs.

    python -m pip install -r conformance/references/requirements.txt
    python crates/rustaerial-sim/benches/contact_mujoco.py

Shapes, masses, heights, steps and the range of the random speeds are those of
stepping.rs. The drone is examples/quadrotor.xml, where plain forces take the place of
our rotors. Each call goes from the start to the end of the motion.
"""

import os

import mujoco
import numpy as np
from free_body_mujoco import compare, prepare
from mujoco import rollout
from quadrotor_references import EXAMPLE, HOVER

SPREAD = 0.1  # m/s and rad/s


def drone():
    model = mujoco.MjModel.from_xml_path(str(EXAMPLE))
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
    # Our model of the benchmark does not have them either.
    model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_SENSOR)
    # The lower side of its box is 0.1 m above the floor.
    model.qpos0[2] = 0.12
    return model


def pile():
    bodies = "".join(
        f'<body pos="{0.21 * (column - 0.5 * (count - 1))} 0 {0.101 + 0.201 * row}"><freejoint/>'
        '<geom type="box" size="0.1 0.1 0.1" mass="1"/></body>'
        for row, count in enumerate([3, 2, 1])
        for column in range(count)
    )
    return mujoco.MjModel.from_xml_string(
        f'<mujoco><worldbody><geom type="plane" size="9 9 1"/>{bodies}</worldbody></mujoco>'
    )


def work(model, copies, threads, steps, control):
    kind = mujoco.mjtState.mjSTATE_FULLPHYSICS
    data = mujoco.MjData(model)
    start = np.zeros((copies, mujoco.mj_stateSize(model, kind)))
    rng = np.random.default_rng(1)
    for row in start:
        mujoco.mj_resetData(model, data)
        data.qvel[:] = rng.uniform(-SPREAD, SPREAD, model.nv)
        mujoco.mj_getState(model, data, row, kind)
    states = np.zeros((copies, steps, start.shape[1]))
    controls = np.full((copies, steps, model.nu), control)
    # Without threads, the work runs in the thread of the caller, as ours does.
    pool = rollout.Rollout(nthread=threads if threads > 1 else 0)
    memory = [mujoco.MjData(model) for _ in range(threads)]

    def step():
        pool.rollout(
            [model] * copies, memory, start, controls, nstep=steps, state=states, skip_checks=True
        )

    return copies * steps, step


def main():
    settings = []
    for name, model, steps, control in [
        ("MuJoCo, a landing", drone(), 250, 0.75 * HOVER),
        ("MuJoCo, six boxes in a pile", pile(), 100, 0.0),
    ]:
        for copies, threads in [(1, 1), (64, 1), (64, os.cpu_count())]:
            line = f"| {name} | {copies} | 64 | {threads} |"
            settings.append(prepare(line, *work(model, copies, threads, steps, control)))
    print(f"MuJoCo {mujoco.__version__}")
    compare(settings)


if __name__ == "__main__":
    main()
