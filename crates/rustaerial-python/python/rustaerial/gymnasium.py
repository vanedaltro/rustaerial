"""The tasks as environments of Gymnasium.

Importing this registers each task that comes with the package under a name:

```python
import gymnasium
import rustaerial.gymnasium

env = gymnasium.make("rustaerial/Hover-v0")
envs = gymnasium.make_vec("rustaerial/Hover-v0", num_envs=1024)
```

Another task goes in as `task=`: a file, or a dictionary from `rustaerial.load_task`.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Any, Literal

import gymnasium
import numpy as np
from gymnasium.spaces import Box
from gymnasium.vector import AutoresetMode, VectorEnv
from gymnasium.vector.utils import batch_space
from numpy.typing import NDArray

from rustaerial._batch import Batch, TaskLike
from rustaerial._errors import RequestError, TaskError
from rustaerial._examples import tasks
from rustaerial._terms import Term

__all__ = ["RustaerialEnv", "RustaerialVectorEnv", "register_tasks"]

_AUTORESET: dict[AutoresetMode, Literal["same_step", "next_step", "disabled"]] = {
    AutoresetMode.NEXT_STEP: "next_step",
    AutoresetMode.SAME_STEP: "same_step",
    AutoresetMode.DISABLED: "disabled",
}


def spaces(batch: Batch) -> tuple[Box, Box]:
    """The spaces of the observation and action of one agent."""
    dtype = batch.observations.dtype.type
    seen = (len(batch.observation_fields),)
    low = np.array([field.low for field in batch.action_fields], dtype)
    high = np.array([field.high for field in batch.action_fields], dtype)
    return Box(-np.inf, np.inf, seen, dtype), Box(low, high, dtype=dtype)


def _single_agent(batch: Batch) -> Batch:
    if len(batch.agents) != 1:
        raise TaskError(
            f"the task '{batch.task['name']}' has {len(batch.agents)} agents, and Gymnasium "
            "knows only one; use rustaerial.pettingzoo, or rustaerial.Batch"
        )
    return batch


def _random_seed() -> int:
    return int(np.random.SeedSequence().generate_state(1, np.uint64)[0])


class RustaerialEnv(gymnasium.Env[NDArray[Any], NDArray[Any]]):
    """One environment. For learning, `RustaerialVectorEnv` is many times faster.

    The step that ends an episode has in its `info` the `reason`, the `final_return` and the
    `final_length`.
    """

    metadata: dict[str, Any] = {"render_modes": []}

    def __init__(
        self,
        task: TaskLike = "hover",
        *,
        dtype: Literal["float32", "float64"] = "float32",
        terms: Sequence[Term] = (),
        render_mode: str | None = None,
    ) -> None:
        if render_mode is not None:
            raise RequestError("there are no pictures yet; leave 'render_mode' out")
        self.render_mode = None
        self.batch = _single_agent(
            Batch(
                task,
                threads=1,
                seed=_random_seed(),
                autoreset="disabled",
                dtype=dtype,
                terms=terms,
            )
        )
        self.observation_space, self.action_space = spaces(self.batch)

    def reset(
        self, *, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[NDArray[Any], dict[str, Any]]:
        """Begins an episode. There are no options."""
        super().reset(seed=seed)
        self.batch.reset(seed)
        return self.batch.observations[0, 0].copy(), {}

    def step(self, action: NDArray[Any]) -> tuple[NDArray[Any], float, bool, bool, dict[str, Any]]:
        """Carries out an action."""
        batch = self.batch
        batch.step(np.asarray(action)[None, None])
        ended, timed_out = bool(batch.ended[0]), bool(batch.timed_out[0])
        info: dict[str, Any] = {}
        if ended or timed_out:
            info["reason"] = batch.reason_names[batch.reasons[0]]
            info["final_return"] = float(batch.final_returns[0, 0])
            info["final_length"] = int(batch.final_lengths[0])
        reward = float(batch.rewards[0, 0])
        return batch.observations[0, 0].copy(), reward, ended, timed_out, info


class RustaerialVectorEnv(VectorEnv[NDArray[Any], NDArray[Any], NDArray[Any]]):
    """Many environments, which make a step together on all processor cores.

    When episodes are over, `infos` has `reason`, `final_return` and `final_length`, each with
    a mask such as `_reason` that says for which environments. With `AutoresetMode.SAME_STEP`
    they are in `infos["final_info"]`, and `infos["final_obs"]` has the last observations.
    """

    metadata: dict[str, Any] = {"render_modes": [], "autoreset_mode": AutoresetMode.NEXT_STEP}

    def __init__(
        self,
        task: TaskLike = "hover",
        num_envs: int = 1,
        *,
        autoreset_mode: AutoresetMode | str = AutoresetMode.NEXT_STEP,
        copy: bool = True,
        threads: int | None = None,
        dtype: Literal["float32", "float64"] = "float32",
        terms: Sequence[Term] = (),
        render_mode: str | None = None,
    ) -> None:
        """Makes the environments.

        `autoreset_mode` is `NEXT_STEP` as in Gymnasium's own vector environments, because its
        wrappers for observations need it. The step after an end then ignores the action and has
        no reward, so learning has to leave it out. `SAME_STEP` wastes no step.

        With `copy=False` the arrays are the memory of the simulator, and the next step
        overwrites them. As a code that compares two observations in a row would then compare
        one with itself, this has to be asked for, as in Gymnasium's own.
        """
        if render_mode is not None:
            raise RequestError("there are no pictures yet; leave 'render_mode' out")
        mode = AutoresetMode(autoreset_mode)
        self.batch = _single_agent(
            Batch(
                task,
                num_envs,
                threads=threads,
                seed=_random_seed(),
                autoreset=_AUTORESET[mode],
                dtype=dtype,
                terms=terms,
            )
        )
        self.num_envs = num_envs
        self.copy = copy
        # Not in the dictionary of the class, which all environments share.
        self.metadata = {**self.metadata, "autoreset_mode": mode}
        self._is_same_step = mode == AutoresetMode.SAME_STEP
        self.single_observation_space, self.single_action_space = spaces(self.batch)
        self.observation_space = batch_space(self.single_observation_space, num_envs)
        self.action_space = batch_space(self.single_action_space, num_envs)
        self._names = np.array(self.batch.reason_names, object)

    def _out(self, array: NDArray[Any]) -> NDArray[Any]:
        return array.copy() if self.copy else array

    def reset(
        self,
        *,
        seed: int | Sequence[int | None] | None = None,
        options: dict[str, Any] | None = None,
    ) -> tuple[NDArray[Any], dict[str, Any]]:
        """Begins new episodes. `options["reset_mask"]` chooses some environments. With one
        seed for all, they differ from each other all the same."""
        first = seed if seed is None or isinstance(seed, int) else seed[0]
        super().reset(seed=first)
        mask = (options or {}).get("reset_mask")
        if mask is None and (seed is None or isinstance(seed, int)):
            self.batch.reset(seed)
        else:
            chosen = np.ones(self.num_envs, np.bool_) if mask is None else mask
            seeds = [seed] * self.num_envs if isinstance(seed, int) else seed
            self._reset_some(chosen, seeds)
        return self._out(self.batch.observations[:, 0]), {}

    def _reset_some(self, chosen: NDArray[np.bool_], seeds: Sequence[int | None] | None) -> None:
        if seeds is None:
            self.batch.reset_some(chosen)
            return
        if len(seeds) != self.num_envs:
            raise RequestError(f"there are {len(seeds)} seeds for {self.num_envs} environments")
        seeded = np.array([seed is not None for seed in seeds])
        if (chosen & ~seeded).any():
            self.batch.reset_some(chosen & ~seeded)
        self.batch.reset_some(chosen & seeded, [seed or 0 for seed in seeds])

    def step(
        self, actions: NDArray[Any]
    ) -> tuple[NDArray[Any], NDArray[Any], NDArray[np.bool_], NDArray[np.bool_], dict[str, Any]]:
        """Carries out an action in each environment."""
        batch = self.batch
        batch.step(np.asarray(actions)[:, None])
        return (
            self._out(batch.observations[:, 0]),
            self._out(batch.rewards[:, 0]),
            self._out(batch.ended),
            self._out(batch.timed_out),
            self._infos(),
        )

    def _infos(self) -> dict[str, Any]:
        batch = self.batch
        over = batch.ended | batch.timed_out
        if not over.any():
            return {}
        final = {
            "reason": np.where(over, self._names[batch.reasons], None),
            "final_return": np.where(over, batch.final_returns[:, 0], 0),
            "final_length": np.where(over, batch.final_lengths, 0),
        }
        final |= {f"_{name}": over.copy() for name in list(final)}
        if not self._is_same_step:
            return final
        return {
            "final_obs": self._out(batch.final_observations[:, 0]),
            "_final_obs": over,
            "final_info": final,
            "_final_info": over.copy(),
        }


def name_of(task: str) -> str:
    """`gate_race` becomes `rustaerial/GateRace-v0`."""
    return f"rustaerial/{''.join(part.capitalize() for part in task.split('_'))}-v0"


def register_tasks() -> None:
    """Registers the tasks that come with the package, which importing this has done."""
    for task in tasks():
        gymnasium.register(
            name_of(task),
            entry_point="rustaerial.gymnasium:RustaerialEnv",
            vector_entry_point="rustaerial.gymnasium:RustaerialVectorEnv",
            kwargs={"task": task},
        )


register_tasks()
