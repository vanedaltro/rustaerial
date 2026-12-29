"""How long MuJoCo needs for the free body of stepping.rs, on the same machine.

    python -m pip install -r conformance/references/requirements.txt
    python crates/rustaerial-sim/benches/free_body_mujoco.py

Both loops run in MuJoCo's own C and C++ code, with one call from Python for some
milliseconds of work: mj_step(..., nstep) for one copy, and rollout for many.
Model, step, integrator, number of steps for each call and the way of measuring
are those of stepping.rs. docs/benchmarks.md explains what is not the same.
"""

import os
import statistics
import time

import mujoco
import numpy as np
from mujoco import rollout

ROUNDS = 25
TARGET = 0.03  # s
STEPS_IN_BATCH = 10
STEPS_ALONE = 1000

# What a free body in empty space has no use for. MuJoCo then skips it.
FLAGS = ["constraint", "contact", "spring", "damper", "actuation", "sensor"]

XML = """
<mujoco>
  <option timestep="0.002" integrator="Euler" gravity="0 0 -9.81">
    <flag {flags}/>
  </option>
  <worldbody>
    <body>
      <freejoint/>
      <inertial mass="1.2" pos="0.01 0 0.02" diaginertia="0.01 0.012 0.02"/>
    </body>
  </worldbody>
</mujoco>
"""


def alone(model):
    data = mujoco.MjData(model)
    data.qvel[:] = np.random.default_rng(1).uniform(-0.5, 0.5, model.nv)
    return STEPS_ALONE, lambda: mujoco.mj_step(model, data, STEPS_ALONE)


def batch(model, copies, threads):
    kind = mujoco.mjtState.mjSTATE_FULLPHYSICS
    data = mujoco.MjData(model)
    start = np.zeros((copies, mujoco.mj_stateSize(model, kind)))
    rng = np.random.default_rng(1)
    for row in start:
        data.qvel[:] = rng.uniform(-0.5, 0.5, model.nv)
        mujoco.mj_getState(model, data, row, kind)
    states = np.zeros((copies, STEPS_IN_BATCH, start.shape[1]))
    models = [model] * copies
    # Without threads, the work runs in the thread of the caller, as ours does.
    pool = rollout.Rollout(nthread=threads if threads > 1 else 0)
    memory = [mujoco.MjData(model) for _ in range(threads)]

    def step():
        # Without checks, this is one call of the C++ function.
        pool.rollout(models, memory, start, nstep=STEPS_IN_BATCH, state=states, skip_checks=True)

    return copies * STEPS_IN_BATCH, step


def measure(step, calls):
    start = time.perf_counter()
    for _ in range(calls):
        step()
    return time.perf_counter() - start


def main():
    cores = os.cpu_count()
    settings = []
    for name, off in [("all parts", []), ("unused parts off", FLAGS)]:
        flags = " ".join(f'{flag}="disable"' for flag in off)
        model = mujoco.MjModel.from_xml_string(XML.format(flags=flags))
        runs = [(1, 1)] + [(copies, n) for copies in (64, 1024, 16384) for n in (1, cores)]
        for copies, threads in runs:
            steps, step = alone(model) if copies == 1 else batch(model, copies, threads)
            measure(step, 1)
            calls = max(1, int(TARGET / measure(step, 1)))
            settings.append((f"| {name} | {copies} | 64 | {threads} |", steps, step, calls, []))
    for _ in range(ROUNDS):
        for _, steps, step, calls, times in settings:
            times.append(measure(step, calls) / calls / steps * 1e9)
    print(f"MuJoCo {mujoco.__version__}")
    print("| Parts | Copies | Bits | Threads | Median ns | Middle half | Least | Million steps/s |")
    print("|---|---|---|---|---|---|---|---|")
    for name, _, _, _, times in settings:
        low, median, high = statistics.quantiles(times, n=4, method="inclusive")
        print(f"{name} {median:.0f} | {low:.0f} to {high:.0f} | {min(times):.0f} | {1e3 / median:.1f} |")


if __name__ == "__main__":
    main()
