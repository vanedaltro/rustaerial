"""Many environments of one task."""

from __future__ import annotations

import json
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np
from numpy.typing import ArrayLike, NDArray

from rustaerial import _engine
from rustaerial._errors import RequestError
from rustaerial._examples import example, tasks
from rustaerial._terms import Term, as_array, plain

TaskLike = str | Path | Mapping[str, Any]
"""The name of a task that comes with the package, the path of a file, or a dictionary."""

Autoreset = Literal["same_step", "next_step", "disabled"]


@dataclass(frozen=True)
class Field:
    """One number of an observation, an action or a command."""

    name: str
    """Such as `velocity/x`."""
    unit: str
    """That of the number before `scale`."""
    scale: float
    """What the number was multiplied with."""
    low: float | None
    high: float | None


def load_task(task: TaskLike) -> dict[str, Any]:
    """Reads a task into a dictionary, which can be changed and given to `Batch`.

    `task` is the name of a task that comes with the package, or the path of a TOML or JSON
    file. The path of its model becomes a full one.
    """
    if isinstance(task, Mapping):
        text, is_toml, folder = json.dumps(plain(task, "")), False, Path()
    else:
        path = Path(task)
        if path.suffix not in (".toml", ".json"):
            if str(task) not in tasks():
                raise FileNotFoundError(
                    f"there is no task '{task}'; there are {', '.join(tasks())}, and a file ends "
                    "with .toml or .json"
                )
            path = example(f"{task}.toml")
        text, is_toml, folder = path.read_text("utf-8"), path.suffix == ".toml", path.parent
    read: dict[str, Any] = json.loads(_engine.read_task(text, is_toml))
    if read["model"]:
        read["model"] = str((folder / read["model"]).resolve())
    return read


class Batch:
    """Many environments of one task, which make a step together on all processor cores.

    ```python
    batch = rustaerial.Batch("hover", envs=1024)
    for _ in range(100):
        batch.step(policy(batch.observations))
        learn(batch.rewards, batch.ended, batch.timed_out)
    ```

    **The arrays are shared with the simulator.** Each stays the same object, and every
    `step`, `reset`, `reset_some` and `restore` overwrites them. Only `actions` stays as you
    wrote it, except after `restore`. Copy what you want to keep: `batch.observations.copy()`.
    Only `actions` and `commands` are for writing. `torch.from_dlpack(array)` makes a tensor on
    the same memory, for which the others are not read-only: what you write there changes what
    you see until the next call, but nothing in the simulator. An array may outlive its batch.
    While a step runs, another thread should not use the arrays: it would find some numbers from
    before and some from after the step.

    Shapes are [envs], [envs, agents] or [envs, agents, numbers]. An environment of a task
    with one vehicle has one agent.
    """

    actions: NDArray[Any]
    """What the agents shall do, [envs, agents, actions]. Numbers outside of the range of their
    `action_fields` are cut to it."""
    commands: NDArray[Any]
    """What the vehicles are told, [envs, agents, commands]."""
    observations: NDArray[Any]
    """What the agents see now, [envs, agents, observations]."""
    final_observations: NDArray[Any]
    """What they saw last in an episode that was over in this step. Other rows mean nothing."""
    rewards: NDArray[Any]
    """[envs, agents]."""
    term_rewards: NDArray[Any]
    """The parts of the reward, [envs, agents, reward_names]."""
    term_ends: NDArray[np.bool_]
    """Which agents each end term caught, [envs, agents, end_names]."""
    ended: NDArray[np.bool_]
    """[envs]. What comes after has no value for learning."""
    timed_out: NDArray[np.bool_]
    """[envs]. The episode could have gone on. Never together with `ended`."""
    reasons: NDArray[np.uint32]
    """[envs], places in `reason_names`. Zero while the episode runs."""
    started: NDArray[np.bool_]
    """[envs], whether `observations` is the first of an episode."""
    seeds: NDArray[np.uint64]
    """[envs]."""
    episodes: NDArray[np.uint64]
    """[envs], how many episodes there were before this one since the seed was given."""
    actions_made: NDArray[np.uint32]
    """[envs], in this episode."""
    returns: NDArray[Any]
    """[envs, agents], the sum of the rewards in this episode."""
    final_returns: NDArray[Any]
    """[envs, agents], that of the last episode that was over."""
    final_term_returns: NDArray[Any]
    """[envs, agents, reward_names], the same for each part."""
    final_lengths: NDArray[np.uint32]
    """[envs], how many actions the last episode had that was over."""

    task: dict[str, Any]
    """The task with all settings, also those that were not given."""
    agents: list[str]
    reward_names: list[str]
    end_names: list[str]
    reason_names: list[str]
    observation_fields: list[Field]
    action_fields: list[Field]
    command_fields: list[Field]
    envs: int
    threads: int
    action_time: float
    """How many seconds an action lasts."""

    def __init__(
        self,
        task: TaskLike,
        envs: int = 1,
        *,
        threads: int | None = None,
        seed: int = 0,
        autoreset: Autoreset = "same_step",
        dtype: Literal["float32", "float64"] = "float32",
        terms: Sequence[Term] = (),
    ) -> None:
        """Makes the environments and begins the first episode of each.

        `threads` is one for each processor if not given. The results do not depend on it.

        `autoreset` says when the next episode begins: in the call that ends one
        (`observations` then has the first of the next, and `final_observations` the last), in
        the call after that, which ignores the action, or only by `reset_some`.

        `terms` has the terms written in Python that the task names.
        """
        if dtype not in ("float32", "float64"):
            raise RequestError(f"'dtype' must be 'float32' or 'float64', not {dtype!r}")
        _whole("envs", envs, 1)
        if threads is not None:
            _whole("threads", threads, 1)
        self._engine = _engine.Batch(
            json.dumps(load_task(task)),
            envs,
            threads,
            _whole("seed", seed, 0),
            autoreset,
            dtype == "float64",
            [term._for_engine() for term in terms],
        )
        for name, kind, shape, memory in self._engine.arrays():
            setattr(self, name, as_array(memory, kind, tuple(shape)))
        self.agents, self.reward_names, self.end_names, self.reason_names = self._engine.names()
        fields = ([Field(*field) for field in kind] for kind in self._engine.fields())
        self.observation_fields, self.action_fields, self.command_fields = fields
        self.task = json.loads(self._engine.task())
        self.envs = envs
        self.threads, self.action_time = self._engine.info()

    def step(self, actions: ArrayLike | None = None) -> None:
        """Lets every environment carry out its action.

        Without `actions`, it is what is in the array `actions`: writing there saves a copy.
        Other Python threads run during the step.
        """
        if actions is not None and actions is not self.actions:
            given = np.asarray(actions)
            if given.shape != self.actions.shape:
                raise RequestError(
                    f"'actions' must have the shape {self.actions.shape}, not {given.shape}"
                )
            np.copyto(self.actions, given, casting="same_kind")
        self._engine.step()

    def reset(self, seed: int | None = None) -> None:
        """Begins a new episode in all environments.

        With a seed they begin again with their first episode, which is always the same for this
        seed. The environments differ from each other all the same.
        """
        self._engine.reset(None if seed is None else _whole("seed", seed, 0))

    def reset_some(self, chosen: ArrayLike, seeds: Sequence[int] | None = None) -> None:
        """Begins a new episode where `chosen`, [envs], is true. `seeds` has one for each
        environment, of which only those of the chosen ones count."""
        mask = np.asarray(chosen)
        if mask.dtype != np.bool_ or mask.ndim != 1:
            raise RequestError("'chosen' must have True or False for each environment")
        if seeds is not None:
            seeds = [_whole("seeds", seed, 0) for seed in seeds]
        self._engine.reset_some(mask.tolist(), seeds)

    def save(self) -> _engine.Saved:
        """Everything that `restore` needs to go on from here, in the middle of all episodes.
        What terms written in Python remember is not in it."""
        return self._engine.save()

    def restore(self, saved: _engine.Saved) -> None:
        """Goes back to a saved state, also one of another batch with the same task, number of
        environments and `dtype`."""
        self._engine.restore(saved)

    def __repr__(self) -> str:
        return f"Batch({self.task['name']!r}, envs={self.envs}, agents={self.agents})"


def _whole(name: str, value: Any, least: int) -> int:
    """A whole number that fits into 64 bit, also one of NumPy."""
    if isinstance(value, int | np.integer) and not isinstance(value, bool):
        if least <= value < 2**64:
            return int(value)
    raise RequestError(f"'{name}' must be a whole number from {least} to 2^64 - 1, not {value!r}")
