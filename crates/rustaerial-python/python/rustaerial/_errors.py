"""What can go wrong. Each class is also one of the usual exceptions of Python."""

from __future__ import annotations

import json
import warnings
from typing import Any


class Error(Exception):
    """Every mistake that this package finds."""


class ModelError(Error, ValueError):
    """A model file is wrong. The message has all mistakes, with their lines."""

    problems: list[dict[str, Any]]
    """The same as data: `file`, `line`, `column`, `element`, `message`, `suggestion`..."""

    def __init__(self, message: str, problems: str = "[]") -> None:
        super().__init__(message)
        self.problems = json.loads(problems)


class TaskError(Error, ValueError):
    """The description of a task is wrong."""


class RequestError(Error, ValueError):
    """An argument, or the new content of a value, makes no sense."""


class UnknownValueError(Error, KeyError):
    """There is no value with this path."""

    # KeyError would show the message in quotes.
    __str__ = Exception.__str__


class RecordingError(Error, OSError):
    """A recording cannot be written."""


class EngineError(Error, RuntimeError):
    """The simulator cannot go on, for example because a term failed or it is in use."""


class SimulationWarning(UserWarning):
    """Something in a model has no effect, or a simulation went beyond a limit."""


def warn_of_model(text: str) -> None:
    """Called for each part of a model file that has no effect."""
    warnings.warn(text, SimulationWarning, stacklevel=4)
