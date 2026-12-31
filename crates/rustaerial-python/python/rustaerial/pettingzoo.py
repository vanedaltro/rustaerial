"""The tasks as parallel environments of PettingZoo, with an agent for each vehicle.

Importing this registers each task that comes with the package under a name:

```python
import pettingzoo
import rustaerial.pettingzoo

env = pettingzoo.make("parallel", "rustaerial/Hover-v0")
```
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Any, Literal

import numpy as np
import pettingzoo
from gymnasium.spaces import Box
from numpy.typing import NDArray

from rustaerial._batch import Batch, TaskLike
from rustaerial._errors import RequestError
from rustaerial._examples import tasks
from rustaerial._terms import Term
from rustaerial.gymnasium import _random_seed, name_of, spaces

__all__ = ["RustaerialParallelEnv", "register_tasks"]


class RustaerialParallelEnv(
    pettingzoo.ParallelEnv[str, NDArray[Any], NDArray[Any]]  # type: ignore[misc]
):
    """One environment with all its vehicles. An episode is over for all of them at once.

    The step that ends an episode has in the `infos` of each agent the `reason`, the
    `final_return`, the `final_length`, and in `caught` the end terms that this agent met.
    """

    metadata: dict[str, Any] = {"render_modes": [], "name": "rustaerial"}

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
        self.batch = Batch(
            task, threads=1, seed=_random_seed(), autoreset="disabled", dtype=dtype, terms=terms
        )
        self.metadata = {**self.metadata, "name": self.batch.task["name"] or "rustaerial"}
        self.possible_agents = list(self.batch.agents)
        self.agents: list[str] = []
        # Each agent has its own, since each can get a seed of its own.
        pairs = {agent: spaces(self.batch) for agent in self.possible_agents}
        self.observation_spaces = {agent: pair[0] for agent, pair in pairs.items()}
        self.action_spaces = {agent: pair[1] for agent, pair in pairs.items()}

    def observation_space(self, agent: str) -> Box:
        """What this agent can see."""
        return self.observation_spaces[agent]

    def action_space(self, agent: str) -> Box:
        """What this agent can do."""
        return self.action_spaces[agent]

    def _observations(self) -> dict[str, NDArray[Any]]:
        rows = self.batch.observations[0]
        return {agent: rows[i].copy() for i, agent in enumerate(self.possible_agents)}

    def reset(
        self, seed: int | None = None, options: dict[str, Any] | None = None
    ) -> tuple[dict[str, NDArray[Any]], dict[str, dict[str, Any]]]:
        """Begins an episode. There are no options."""
        self.batch.reset(seed)
        self.agents = list(self.possible_agents)
        return self._observations(), {agent: {} for agent in self.agents}

    def step(
        self, actions: Mapping[str, NDArray[Any]]
    ) -> tuple[
        dict[str, NDArray[Any]],
        dict[str, float],
        dict[str, bool],
        dict[str, bool],
        dict[str, dict[str, Any]],
    ]:
        """Carries out an action of each agent. After the end of an episode it does nothing
        until a reset."""
        if not self.agents:
            return {}, {}, {}, {}, {}
        missing = [agent for agent in self.agents if agent not in actions]
        if missing:
            raise RequestError(f"there is no action for {', '.join(missing)}")
        batch, agents = self.batch, self.agents
        batch.step(np.stack([np.asarray(actions[agent]) for agent in agents])[None])
        ended, timed_out = bool(batch.ended[0]), bool(batch.timed_out[0])
        infos: dict[str, dict[str, Any]] = {agent: {} for agent in agents}
        if ended or timed_out:
            for index, agent in enumerate(agents):
                caught = np.flatnonzero(batch.term_ends[0, index])
                infos[agent] = {
                    "reason": batch.reason_names[batch.reasons[0]],
                    "caught": [batch.end_names[term] for term in caught],
                    "final_return": float(batch.final_returns[0, index]),
                    "final_length": int(batch.final_lengths[0]),
                }
            self.agents = []
        rewards = {agent: float(batch.rewards[0, i]) for i, agent in enumerate(agents)}
        return (
            self._observations(),
            rewards,
            dict.fromkeys(agents, ended),
            dict.fromkeys(agents, timed_out),
            infos,
        )


def register_tasks() -> None:
    """Registers the tasks that come with the package, which importing this has done."""
    for task in tasks():
        pettingzoo.register(
            "parallel",
            name_of(task),
            entry_point="rustaerial.pettingzoo:RustaerialParallelEnv",
            kwargs={"task": task},
        )


register_tasks()
