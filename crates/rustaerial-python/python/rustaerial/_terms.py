"""Parts of a task that are written in Python and work on whole batches."""

from __future__ import annotations

import json
import math
from collections.abc import Callable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, ClassVar

import numpy as np
from numpy.typing import ArrayLike, NDArray

from rustaerial._engine import Memory
from rustaerial._errors import RequestError, TaskError


class Inputs(dict[str, NDArray[Any]]):
    """What a term asked for, by name. Each array has the shape [envs, agents, numbers].

    The arrays belong to the term, which may keep or change them.
    """

    started: NDArray[np.bool_] | None = None
    """`None` in the call for each step. Observations are called a second time if environments
    began a new episode. This then says which, and only their rows of the result count."""


@dataclass(frozen=True)
class Term:
    """A term written in Python: use `ObservationTerm`, `RewardTerm` or `EndTerm`.

    Give it to a batch in `terms`, and use its `name` in the task like that of any other term.
    A term with the name of a built-in one replaces it.

    `function` is called once for each step with the `Inputs` of all environments. `inputs`
    names the observations that it needs: names such as `"velocity"`, or tables with settings
    such as `{"term": "velocity", "name": "speed"}`. The policy does not see them.
    """

    name: str
    function: Callable[[Inputs], ArrayLike]
    inputs: Sequence[str | Mapping[str, Any]] = ()

    _kind: ClassVar[str] = ""

    def _numbers(self) -> list[tuple[str, str]]:
        return []

    def _for_engine(self) -> tuple[str, str, list[tuple[str, str]], str, Callable[..., Any]]:
        if not self._kind:
            raise RequestError("a term is an ObservationTerm, a RewardTerm or an EndTerm")
        uses = [{"term": use} if isinstance(use, str) else use for use in self.inputs]
        inputs = json.dumps(plain(uses, f"own term '{self.name}', input"))
        return self.name, self._kind, self._numbers(), inputs, self._call

    def _call(
        self,
        table: Memory,
        dtype: str,
        shape: tuple[int, int, int],
        columns: list[tuple[str, int, int]],
        started: Memory | None,
    ) -> NDArray[Any]:
        numbers = as_array(table, dtype, shape, copy=True)
        inputs = Inputs({name: numbers[..., first:end] for name, first, end in columns})
        if started is not None:
            inputs.started = as_array(started, "bool", shape[:1], copy=True)
        result = np.asarray(self.function(inputs))
        needed: tuple[int, ...] = shape[:2]
        if isinstance(self, ObservationTerm) and (len(self.fields) != 1 or result.ndim == 3):
            needed = (*needed, len(self.fields))
        if result.shape != needed:
            raise ValueError(
                f"the result must have the shape {needed}, one row for each environment and in "
                f"it one for each agent, not {result.shape}"
            )
        return np.ascontiguousarray(result, dtype)


@dataclass(frozen=True)
class ObservationTerm(Term):
    """Something that the policy sees. The result has the shape [envs, agents, fields]."""

    fields: Sequence[str | tuple[str, str]] = ("",)
    """The names of its numbers, or pairs of name and unit."""

    _kind: ClassVar[str] = "observation"

    def _numbers(self) -> list[tuple[str, str]]:
        return [(field, "1") if isinstance(field, str) else field for field in self.fields]


@dataclass(frozen=True)
class RewardTerm(Term):
    """Something to reward. The result has the shape [envs, agents]."""

    _kind: ClassVar[str] = "reward"


@dataclass(frozen=True)
class EndTerm(Term):
    """A reason to end an episode. The result has the shape [envs, agents]; any number but
    zero, or `True`, ends the episode for all agents of the environment."""

    _kind: ClassVar[str] = "end"


def as_array(
    memory: Memory, dtype: str, shape: tuple[int, ...], *, copy: bool = False
) -> NDArray[Any]:
    """An array on this memory, which it keeps alive."""
    if 0 in shape:
        return np.empty(shape, dtype)
    array = np.frombuffer(memory, dtype).reshape(shape)
    return array.copy() if copy else array


def plain(value: Any, place: str) -> Any:
    """Settings for JSON, which does not know the numbers of NumPy and paths. `place` is where
    they are, such as `'reward' 2: 'weight'`, for the message about one that cannot be."""
    if isinstance(value, np.ndarray | np.generic):
        value = value.tolist()
    if isinstance(value, Mapping):
        start = f"{place}: " if place else ""
        return {key: plain(inside, f"{start}'{key}'") for key, inside in value.items()}
    if isinstance(value, list | tuple):
        return [plain(inside, f"{place} {number}") for number, inside in enumerate(value, 1)]
    if isinstance(value, Path):
        return str(value)
    if value is None:
        raise TaskError(f"task: {place} is None; leave it out if it shall have its default")
    if isinstance(value, float) and not math.isfinite(value):
        raise TaskError(f"task: {place} must be a finite number, not {value}")
    if not isinstance(value, str | int | float):
        raise TaskError(f"task: {place} cannot be {value!r}")
    return value
