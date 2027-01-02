"""A model without a task."""

from __future__ import annotations

import json
import warnings
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from os import PathLike, fspath
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from rustaerial import _engine
from rustaerial._analysis import Analysis
from rustaerial._errors import RequestError, SimulationWarning, warn_of_model

Value = float | int | bool | str | NDArray[np.float64] | None


@dataclass(frozen=True)
class ValueInfo:
    """What a named value is."""

    path: str
    unit: str
    description: str
    kind: str
    """`state`, `input`, `parameter` or `derived`."""
    components: list[str]
    """The names of its numbers, if there are several. Each has a path of its own."""
    change: str
    """When it can be changed: `never`, `at_start` or `always`."""
    is_per_copy: bool


@dataclass(frozen=True)
class RunSummary:
    """What a run did."""

    end: str
    """`completed`, or `failed` if every copy failed."""
    steps: int
    steps_left: int
    time: float
    simulated_time: float
    wall_time: float
    copies: int
    threads: int
    failures: list[dict[str, Any]]
    """The copies that stopped, because their next step would not be finite."""
    warnings: list[str]


class Simulation(Analysis):
    """A model that is simulated, in one or many copies.

    ```python
    simulation = rustaerial.Simulation("quadrotor.xml", {"actuator/*/control": 2.943})
    simulation.run(2.0)
    print(simulation["body/chassis/position/z"])
    ```

    Everything has a name, which `search` finds. `simulation[path]` reads the first copy, and
    `simulation[path] = value` changes all copies.
    """

    def __init__(
        self,
        model: str | PathLike[str],
        changes: Mapping[str, Any] | None = None,
        *,
        copies: int = 1,
        threads: int | None = None,
        seed: int = 0,
        keyframe: str | None = None,
        settle_rotors: bool = False,
        strict: bool = False,
        start: str | PathLike[str] | None = None,
        text_folder: str | PathLike[str] | None = None,
    ) -> None:
        """Loads a model file and puts its copies at the start.

        `changes` has what is different from the file, by path. With `settle_rotors`, rotors
        begin with the speed that fits their control. `start` is a file that `trim` has written.
        `strict` makes warnings errors. With `text_folder`, `model` is not a path but the text of a
        model, and names other files relative to this folder.
        """
        model = fspath(model)
        text_path = None
        if text_folder is not None:
            text_path = str(Path(text_folder) / "model.xml")
        elif not Path(model).exists():
            raise FileNotFoundError(f"there is no model file '{model}'")
        self._engine = _engine.Simulation(
            model,
            text_path,
            _changes(changes or {}),
            copies,
            threads,
            seed,
            keyframe,
            settle_rotors,
            strict,
            None if start is None else fspath(start),
        )
        self._failed = 0
        for warning in self._engine.warnings():
            warn_of_model(warning)

    def step(self, steps: int = 1) -> RunSummary:
        """Makes some steps with all copies. Other Python threads run meanwhile."""
        return self._summary(self._engine.run(steps, 0.0, None))

    def run(self, seconds: float, *, speed: float | None = None) -> RunSummary:
        """Runs for this many seconds of simulated time, as fast as possible or with `speed`
        simulated seconds in each real one. Ctrl-C ends it after a whole step."""
        return self._summary(self._engine.run(None, seconds, speed))

    def _summary(self, text: str) -> RunSummary:
        summary = RunSummary(**json.loads(text))
        for warning in summary.warnings:
            warnings.warn(warning, SimulationWarning, stacklevel=3)
        if len(summary.failures) > self._failed:
            first = summary.failures[0]
            warnings.warn(
                f"{len(summary.failures)} of {summary.copies} copies stopped, because their next "
                f"step would not be finite: copy {first['copy']} at {first['time']:.4g} s",
                SimulationWarning,
                stacklevel=3,
            )
        self._failed = len(summary.failures)
        return summary

    @property
    def time(self) -> float:
        """The simulated time in seconds."""
        return self._engine.time()

    @property
    def info(self) -> dict[str, Any]:
        """What the model has and how it runs: `bodies`, `rotors`, `mass`, `timestep`..."""
        info: dict[str, Any] = json.loads(self._engine.info())
        return info

    def read(self, path: str, copy: int = 0) -> Value:
        """Reads a value of a copy. Several numbers are an array."""
        return _shown(self._engine.read(path, copy))

    def read_all(self, pattern: str = "*", copy: int = 0) -> dict[str, Value]:
        """Reads all values that a pattern chooses, such as `rotor/*/speed` or `body`."""
        return {path: _shown(v) for path, v in self._engine.read_all(pattern, copy).items()}

    def read_copies(self, path: str) -> NDArray[Any]:
        """Reads a value of all copies: an array with a row for each."""
        return np.array(self._engine.read_copies(path))

    def change(self, changes: Mapping[str, Any], copy: int | None = None) -> None:
        """Changes values of one copy or all. Paths can be patterns. If one is wrong, nothing
        changes."""
        self._engine.change(_changes(changes), copy)

    def attach(self, equality: str, copy: int | None = None) -> None:
        """Lets an equality of two bodies, such as `equality/gripper`, hold them from now on as
        they are, in one copy or all. Nothing jumps. The forces act at the first place of the
        equality, and it does not matter how far away the other body is. So look at `contacts`
        first: a load that is far away swings before it comes to rest."""
        self._engine.attach(equality, copy)

    def release(self, equality: str, copy: int | None = None) -> None:
        """Lets go of what an equality holds, in one copy or all."""
        self._engine.release(equality, copy)

    def __getitem__(self, path: str) -> Value:
        return self.read(path)

    def __setitem__(self, path: str, value: Any) -> None:
        self.change({path: value})

    # Python would otherwise try the numbers from 0 on.
    __iter__ = None

    def search(self, text: str = "") -> list[ValueInfo]:
        """The values that have all these words in their path, unit or description."""
        return [ValueInfo(**info) for info in json.loads(self._engine.search(text))]

    def reset(self) -> None:
        """Goes back to the start, with what was changed before the first step."""
        self._engine.reset()
        self._failed = 0

    def _has_begun(self) -> None:
        self._failed = 0

    def set_threads(self, threads: int | None) -> None:
        """Chooses the number of threads, which does not change the results."""
        self._engine.set_threads(threads)

    def contacts(self, copy: int = 0) -> list[dict[str, Any]]:
        """Where shapes of a copy touch now, and with which force."""
        contacts: list[dict[str, Any]] = json.loads(self._engine.contacts(copy))
        return contacts

    def first_touch(self, copy: int = 0) -> dict[str, Any] | None:
        """What touched first in a copy since the start."""
        touch: dict[str, Any] | None = json.loads(self._engine.first_touch(copy))
        return touch

    def start_recording(
        self,
        path: str | PathLike[str],
        values: Iterable[str] = (),
        *,
        hertz: float | None = None,
        every: int = 1,
        copies: Iterable[int] | None = None,
        overwrite: bool = False,
    ) -> None:
        """Writes `values`, which are paths and patterns, into a `.csv` or `.parquet` file
        during all runs until `finish_recording`: `hertz` times in each simulated second, or
        after `every` so many steps. Without `values` it is what the command line records."""
        if isinstance(values, str):
            raise RequestError("'values' must be a list of paths, not a single text")
        chosen = None if copies is None else list(copies)
        self._engine.start_recording(fspath(path), list(values), hertz, every, chosen, overwrite)

    def finish_recording(self) -> dict[str, Any]:
        """Closes the file, and gives its `path`, `format`, `rows` and `columns`."""
        summary: dict[str, Any] = json.loads(self._engine.finish_recording())
        return summary

    def __repr__(self) -> str:
        info = self.info
        return f"Simulation({info['model']!r}, copies={info['copies']}, time={info['time']:.4g})"


def _changes(changes: Mapping[str, Any]) -> list[tuple[str, Any]]:
    def plain(value: Any) -> Any:
        return value.tolist() if isinstance(value, np.ndarray | np.generic) else value

    return [(path, plain(value)) for path, value in changes.items()]


def _shown(value: Any) -> Value:
    return np.array(value) if isinstance(value, list) else value
