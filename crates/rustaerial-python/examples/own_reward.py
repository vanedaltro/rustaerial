"""Changes a task that comes with the package, with a reward written in Python."""

import numpy as np

import rustaerial
from rustaerial import Inputs, RewardTerm


def is_near(inputs: Inputs) -> np.ndarray:
    """One for each step within 10 cm of the target. Gets all environments at once."""
    distance = np.linalg.norm(inputs["target_offset"], axis=-1)
    return distance < 0.1


task = rustaerial.load_task("hover")
task["time_limit"] = 2
task["reward"] = [{"term": "near", "weight": 0.5}, "closeness"]

near = RewardTerm("near", is_near, inputs=["target_offset"])
batch = rustaerial.Batch(task, envs=16, terms=[near])
for _ in range(100):
    batch.step()
print(dict(zip(batch.reward_names, batch.term_rewards.mean(axis=(0, 1)), strict=True)))
