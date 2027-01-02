"""A simulator for robots that fly, for reinforcement learning.

- `Simulation` loads a model, steps it, and reads, changes and records named values. It also finds
  steady flights and their linear models.
- `Batch` is many environments of one task, whose arrays are shared with NumPy and PyTorch.
- `Broadcast` lets the terminal app watch a training while it runs.
- `rustaerial.gymnasium` and `rustaerial.pettingzoo` offer the tasks to learning libraries.

Units are SI; x points forward, y left and z up; quaternions have the scalar first.
"""

from rustaerial._analysis import LinearModel, Mode, Sweep, Trim
from rustaerial._batch import Batch, Field, TaskLike, load_task
from rustaerial._broadcast import Broadcast
from rustaerial._engine import __version__
from rustaerial._errors import (
    EngineError,
    Error,
    ModelError,
    RecordingError,
    RequestError,
    SimulationWarning,
    TaskError,
    UnknownValueError,
)
from rustaerial._examples import example, tasks
from rustaerial._simulation import RunSummary, Simulation, ValueInfo
from rustaerial._terms import EndTerm, Inputs, ObservationTerm, RewardTerm

__all__ = [
    "Batch",
    "Broadcast",
    "EndTerm",
    "EngineError",
    "Error",
    "Field",
    "Inputs",
    "LinearModel",
    "Mode",
    "ModelError",
    "ObservationTerm",
    "RecordingError",
    "RequestError",
    "RewardTerm",
    "RunSummary",
    "Simulation",
    "SimulationWarning",
    "Sweep",
    "TaskError",
    "TaskLike",
    "Trim",
    "UnknownValueError",
    "ValueInfo",
    "__version__",
    "example",
    "load_task",
    "tasks",
]
