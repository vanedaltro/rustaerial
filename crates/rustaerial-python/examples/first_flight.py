"""Flies a quadrotor by hand, then many of them as learning environments. Needs only NumPy."""

import numpy as np

import rustaerial

# A model alone. Four rotors carry 1.2 kg, each with a quarter of the thrust in newtons.
simulation = rustaerial.Simulation(
    rustaerial.example("quadrotor.xml"),
    {"actuator/*/control": 1.2 * 9.81 / 4},
    settle_rotors=True,
)
simulation.run(2.0)
print(f"after {simulation.time} s at a height of {simulation['body/chassis/position/z']:.3f} m")

# 64 environments of a task that comes with the package, with random actions.
batch = rustaerial.Batch("hover", envs=64, seed=1)
random = np.random.default_rng(1)
over = 0
for _ in range(500):
    batch.step(random.uniform(-1, 1, batch.actions.shape))
    over += np.count_nonzero(batch.ended | batch.timed_out)
print(f"{over} episodes, the last ones with a mean return of {batch.final_returns.mean():.2f}")
