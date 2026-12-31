"""The hover task beside other simulators that run on the CPU of the same machine.

    pip install crazyflow==0.4.0 mujoco==4.2.0
    python crates/rustaerial-python/benches/other_simulators.py

Install the wheel of this package too, in an environment made for this: Crazyflow needs JAX.
All fly one quadrotor at 500 steps per second with Euler's method and act 100 times a second,
without contact and sensors. docs/benchmarks.md says what is not the same.
"""

from __future__ import annotations

import argparse
import os
import time
from collections.abc import Callable

import jax
import jax.numpy as jnp
import mujoco
import numpy as np
from crazyflow.dynamics import Dynamics
from crazyflow.envs.reach_pos_env import ReachPosEnv
from environments import Line, compare, ours, table
from mujoco import rollout

import rustaerial

ENVS = [1, 1024, 16384]
STEPS = 5  # of the engine for each action


class MujocoHover:
    """The task `hover` written with NumPy around MuJoCo's own loop over many copies.

    Observations, rewards, ends and new episodes are those of `examples/hover.toml`.
    """

    def __init__(self, envs: int, threads: int) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(rustaerial.example("quadrotor.xml")))
        self.model.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
        for unused in ("CONTACT", "CONSTRAINT", "SPRING", "DAMPER", "SENSOR"):
            self.model.opt.disableflags |= getattr(mujoco.mjtDisableBit, f"mjDSBL_{unused}")
        kind = mujoco.mjtState.mjSTATE_FULLPHYSICS
        data = mujoco.MjData(self.model)
        self.start = np.zeros(mujoco.mj_stateSize(self.model, kind))
        mujoco.mj_getState(self.model, data, self.start, kind)
        self.random = np.random.default_rng(1)
        # Time, position, attitude, velocity, turn rate.
        self.states = np.tile(self.start, (envs, 1))
        self.within = np.zeros((envs, STEPS, len(self.start)))
        self.begin(np.ones(envs, np.bool_))
        self.pool = rollout.Rollout(nthread=threads if threads > 1 else 0)
        self.memory = [mujoco.MjData(self.model) for _ in range(threads)]
        self.models = [self.model] * envs

    def begin(self, chosen: np.ndarray) -> None:
        self.states[chosen] = self.start
        spread = self.random.uniform(-0.5, 0.5, (np.count_nonzero(chosen), 3))
        self.states[chosen, 1:4] += spread

    def step(self, actions: np.ndarray) -> tuple[np.ndarray, ...]:
        thrusts = 4 + 4 * np.clip(actions, -1, 1)
        controls = np.repeat(thrusts[:, None], STEPS, axis=1)
        self.pool.rollout(
            self.models, self.memory, self.states, controls,
            nstep=STEPS, state=self.within, skip_checks=True,
        )  # fmt: skip
        self.states[:] = self.within[:, -1]
        time, turn_rate = self.states[:, 0], self.states[:, 11:14]
        last = self.observe()
        distance = np.linalg.norm(last[:, :3], axis=1)
        reward = np.exp(-0.5 * (distance / 0.5) ** 2) + 0.5 * np.exp(-0.5 * (distance / 0.1) ** 2)
        reward -= 0.01 * np.square(turn_rate).sum(axis=1)
        ended = (distance > 2) | (self.states[:, 3] < 0.02)
        timed_out = ~ended & (time >= 5 - 1e-6)
        over = ended | timed_out
        if over.any():
            self.begin(over)
        return self.observe() if over.any() else last, reward, ended, timed_out, last

    def observe(self) -> np.ndarray:
        s = self.states
        w, x, y, z = s[:, 4], s[:, 5], s[:, 6], s[:, 7]
        matrix = [
            1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
            2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
        ]  # fmt: skip
        offset = np.array([0, 0, 1]) - s[:, 1:4]
        return np.column_stack([offset, s[:, 8:11], *matrix, s[:, 11:14]])


def with_mujoco(envs: int, threads: int) -> Line:
    hover = MujocoHover(envs, threads)
    random = np.random.default_rng(1)
    actions = [-0.264 + random.uniform(-0.3, 0.3, (envs, 4)) for _ in range(16)]
    calls = 0

    def call() -> None:
        nonlocal calls
        hover.step(actions[calls % len(actions)])
        calls += 1

    for _ in range(100):
        call()
    return Line("MuJoCo and NumPy, motors", envs, threads, call)


def with_crazyflow(envs: int, dynamics: Dynamics) -> Line:
    """Its own environment for reaching a place, which gets angles and a thrust."""
    env = ReachPosEnv(num_envs=envs, freq=500 // STEPS, max_episode_time=5, dynamics=dynamics)
    env.reset(seed=1)
    low, high = env.single_action_space.low, env.single_action_space.high
    # As far from hovering as ours: up to 0.18 rad, and 30 % of the thrust.
    params = env.sim.data.params
    weight = float(np.ravel(params.mass)[0]) * 9.81
    center = np.array([0, 0, 0, weight], np.float32)
    size = np.array([0.18, 0.18, 0, 0.3 * weight], np.float32)
    random = np.random.default_rng(1)
    noise = random.uniform(-1, 1, (16, envs, 4)).astype(np.float32)
    actions = [jnp.asarray(np.clip(center + size * part, low, high)) for part in noise]
    calls = 0

    def call() -> None:
        nonlocal calls
        jax.block_until_ready(env.step(actions[calls % len(actions)]))
        calls += 1

    for _ in range(100):
        call()
    return Line(f"Crazyflow, {dynamics}, attitude", envs, threads_used(call), call)


def threads_used(call: Callable[[], object]) -> int:
    """The processor time of many calls for each second that they take, rounded."""
    wall, own = time.perf_counter(), time.process_time()
    for _ in range(100):
        call()
    return round((time.process_time() - own) / (time.perf_counter() - wall))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--rounds", type=int, default=15)
    given = parser.parse_args()
    cores = os.cpu_count() or 1
    task = {**rustaerial.load_task("hover"), "contact": "off", "sensors": False}
    attitude = {**task, "action": "attitude"}
    # JAX chooses its threads itself, and uses few. So ours are also measured with one.
    lines = [ours("rustaerial, attitude", attitude, 1024, 1), with_mujoco(1024, 1)]
    for envs in ENVS:
        threads = 1 if envs == 1 else cores
        lines += [
            ours("rustaerial, motors", task, envs, threads),
            ours("rustaerial, attitude", attitude, envs, threads),
            with_mujoco(envs, threads),
            with_crazyflow(envs, Dynamics.first_principles),
            with_crazyflow(envs, Dynamics.so_rpy),
        ]
    compare(lines, given.rounds)
    print(
        f"rustaerial {rustaerial.__version__}, MuJoCo {mujoco.__version__}, JAX {jax.__version__}"
    )
    table(lines)


if __name__ == "__main__":
    main()
