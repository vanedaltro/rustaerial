"""Steady flights, linear models and sweeps of a simulation."""

from __future__ import annotations

import json
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from os import PathLike, fspath
from typing import TYPE_CHECKING, Any, Literal

import numpy as np
from numpy.typing import NDArray

from rustaerial._errors import RequestError

if TYPE_CHECKING:
    from rustaerial import _engine

Wanted = float | tuple[float, float]
"""A number that is given, or the two limits between which it is to be found."""

Kind = Literal["flight", "glide", "ground", "longitudinal", "full", "turn", "pull-up"]
SpeedOf = Literal["air", "calibrated-air", "ground"]
Prefer = Literal["nearest", "power"]


@dataclass(frozen=True)
class Trim:
    """A steady flight, or the nearest state if there is none. Numbers are in SI units and
    radians."""

    is_steady: bool
    outcome: str
    """`steady`, `restless` if a control system goes on changing, `touching`, `tied` to a body that
    moves in another way, or `not_found`."""
    message: str
    """The same in words. Without a steady flight, it says what is in the way."""
    limiting: str | None
    """The number that is in the way, if one alone is."""
    numbers: dict[str, float]
    """What was found: numbers of the flight and control values."""
    flight: dict[str, float]
    """The whole flight, such as its `speed`, `climb angle` and `bank`."""
    units: dict[str, str]
    limits: dict[str, str]
    """Which of the numbers are at a limit: `lower` or `upper`."""
    left: dict[str, float]
    """What is left of each acceleration and the like."""
    power: float
    """The mechanical power that it takes, in W."""
    freedom: int
    """How many more numbers could have been given."""
    is_best: bool
    """Whether nothing better is near, as far as anything is preferred."""
    restless: list[str]
    evaluations: int
    file: str | None
    """The start that was written."""


@dataclass(frozen=True)
class Mode:
    """A way in which a vehicle moves by itself."""

    value: complex
    """Its eigenvalue."""
    growth: float
    """How fast it grows, in 1/s. Below zero if it dies out, and `-inf` if that takes a single step
    of a model in steps. Then its frequency is `inf`."""
    swing: float
    """How fast it swings, in rad/s."""
    frequency: float
    """Its natural frequency in rad/s."""
    damping: float
    """Its share of the critical damping."""


@dataclass(frozen=True)
class LinearModel:
    """`x' = a x + b u` and `y = c x + d u`, counted from the values where it was computed. With a
    `timestep`, `x'` is the next `x` instead of its rate."""

    a: NDArray[np.float64]
    b: NDArray[np.float64]
    c: NDArray[np.float64]
    d: NDArray[np.float64]
    timestep: float | None
    states: list[str]
    inputs: list[str]
    outputs: list[str]
    units: dict[str, str]
    state_values: NDArray[np.float64]
    input_values: NDArray[np.float64]
    output_values: NDArray[np.float64]
    drift: NDArray[np.float64]
    """How fast each state changes there, which is zero in a steady flight."""
    modes: list[Mode]
    """The slowest first."""
    error: float
    """An estimate of the largest error, as a share of the largest number of its column."""
    corners: list[str]
    """States and inputs at a corner of the forces, for which no linear model is right."""
    trim: Trim | None
    file: str | None


@dataclass(frozen=True)
class Sweep:
    """The steady flights over a grid. Each array has an axis for each of `axes`."""

    axes: dict[str, NDArray[np.float64]]
    is_steady: NDArray[np.bool_]
    marks: NDArray[np.str_]
    """`steady`, or what is in the way."""
    power: NDArray[np.float64]
    numbers: dict[str, NDArray[np.float64]]
    """What was found. NaN where a point does not have this number."""
    units: dict[str, str]
    file: str | None


class Analysis:
    """The part of `Simulation` that looks for steady flights."""

    _engine: _engine.Simulation

    def trim(
        self,
        numbers: Mapping[str, Wanted] | None = None,
        *,
        kind: Kind = "flight",
        vehicle: str = "",
        speed_of: SpeedOf | None = None,
        prefer: Prefer = "nearest",
        begin: bool = False,
        file: str | PathLike[str] | None = None,
        overwrite: bool = False,
    ) -> Trim:
        """Finds a steady flight: a state in which no speed changes, and the controls for it.

        ```python
        simulation.trim()                                      # a hover
        simulation.trim({"speed": 8, "climb angle": 0.1})      # a climb
        simulation.trim({"speed": 9, "tilt_servo": (0, 1.6)}, prefer="power")
        ```

        `numbers` are in SI units and radians. A pair has the limits of a number that is to be
        found. Names are `height`, `speed`, `climb angle`, `track`, `angle of attack`, `sideslip`,
        `bank`, `turn rate` and `pull-up rate`, those of actuators and joints, and the values of an
        aircraft. What pushes at the vehicle, and the surfaces and throttles of an aircraft, are
        found without asking. `kind` is another kind of flight, such as `glide` or `ground`, or a
        mode of JSBSim. The search begins with the first copy as it is now.

        With `begin`, all copies go there, as their new start. `file` keeps this start for
        `Simulation(..., start=file)` and for `rustaerial run --start`. Without a steady flight,
        neither happens, and `is_steady` is false.
        """
        request = json.dumps(_trim(numbers, kind, vehicle, speed_of, prefer))
        found = json.loads(self._engine.trim(request, begin, _path(file), overwrite))
        if begin and found["trim"]["is_steady"]:
            self._has_begun()
        return _trimmed(found["trim"], found["file"])

    def linearize(
        self,
        numbers: Mapping[str, Wanted] | None = None,
        *,
        kind: Kind = "flight",
        vehicle: str = "",
        speed_of: SpeedOf | None = None,
        prefer: Prefer = "nearest",
        around_trim: bool = True,
        states: Iterable[str] = (),
        inputs: Iterable[str] = (),
        outputs: Iterable[str] = (),
        steps: int = 0,
        sampled: float | None = None,
        file: str | PathLike[str] | None = None,
        overwrite: bool = False,
    ) -> LinearModel:
        """The linear model around a steady flight, which is asked for as in `trim`, or around the
        present state of the first copy without `around_trim`.

        `states`, `inputs` and `outputs` choose some by their names; outputs can also be
        `altitude`, `airspeed`, `pitch`, `load factor` and the like, or values of an aircraft. It is
        in continuous time, or over so many `steps` of the simulation with all that it remembers,
        or `sampled` with this time in seconds from step to step. `file` ends with `.npz` or `.mat`.
        """
        trim = _trim(numbers, kind, vehicle, speed_of, prefer)
        request = {
            "trim": trim if around_trim else None,
            "linear": {
                "vehicle": vehicle,
                "states": _names("states", states),
                "inputs": _names("inputs", inputs),
                "outputs": _names("outputs", outputs),
                "steps": steps,
            },
            "sampled": sampled,
            "output": None if file is None else {"path": fspath(file), "overwrite": overwrite},
        }
        found = json.loads(self._engine.linearize(json.dumps(request)))
        sides = [found[side] for side in ("states", "inputs", "outputs")]
        names = [[signal["name"] for signal in side] for side in sides]
        values = [np.array([signal["value"] for signal in side], dtype=float) for side in sides]
        count = [len(side) for side in sides]
        modes = [_mode(mode) for mode in found["modes"]]
        return LinearModel(
            a=np.array(found["a"], dtype=float).reshape(count[0], count[0]),
            b=np.array(found["b"], dtype=float).reshape(count[0], count[1]),
            c=np.array(found["c"], dtype=float).reshape(count[2], count[0]),
            d=np.array(found["d"], dtype=float).reshape(count[2], count[1]),
            timestep=found["timestep"],
            states=names[0],
            inputs=names[1],
            outputs=names[2],
            units={signal["name"]: signal["unit"] for side in sides for signal in side},
            state_values=values[0],
            input_values=values[1],
            output_values=values[2],
            drift=np.array(found["drift"], dtype=float),
            modes=modes,
            error=found["error"],
            corners=found["corners"],
            trim=None if found["trim"] is None else _trimmed(found["trim"], None),
            file=found["file"],
        )

    def sweep(
        self,
        over: Mapping[str, Iterable[float]],
        numbers: Mapping[str, Wanted] | None = None,
        *,
        kind: Kind = "flight",
        vehicle: str = "",
        speed_of: SpeedOf | None = None,
        prefer: Prefer = "nearest",
        file: str | PathLike[str] | None = None,
        overwrite: bool = False,
    ) -> Sweep:
        """The steady flights for all combinations of the values of `over`.

        ```python
        simulation.sweep({"speed": np.linspace(0, 16, 9), "tilt": np.radians(range(0, 91, 5))})
        ```

        The search begins at the first value of each axis, which should be an easy one. `numbers`
        and the others are as in `trim`, and hold for all points. `file` ends with `.csv`.
        """
        axes = {name: np.array(list(values), dtype=float) for name, values in over.items()}
        request = {
            "trim": _trim(numbers, kind, vehicle, speed_of, prefer),
            "axes": [{"name": name, "values": values.tolist()} for name, values in axes.items()],
        }
        found = json.loads(self._engine.sweep(json.dumps(request), _path(file), overwrite))
        points = found["points"]
        shape = tuple(len(values) for values in axes.values())
        units = dict(zip(found["axes"], found["units"], strict=True))
        numbers_found: dict[str, NDArray[np.float64]] = {}
        for place, point in enumerate(points):
            for number in point["numbers"]:
                name = number["name"]
                units[name] = number["unit"]
                if name not in numbers_found:
                    numbers_found[name] = np.full(len(points), np.nan)
                numbers_found[name][place] = number["value"]
        return Sweep(
            axes=dict(zip(found["axes"], axes.values(), strict=True)),
            is_steady=np.array([point["is_steady"] for point in points]).reshape(shape),
            marks=np.array([point["mark"] for point in points]).reshape(shape),
            power=np.array([point["power"] for point in points], dtype=float).reshape(shape),
            numbers={name: values.reshape(shape) for name, values in numbers_found.items()},
            units=units,
            file=found["file"],
        )

    def _has_begun(self) -> None:
        """The copies are at a new start."""


def _mode(found: dict[str, Any]) -> Mode:
    """JSON has no infinite numbers. What dies out within one step has null for them."""
    growth, frequency = found["growth"], found["frequency"]
    return Mode(
        value=complex(*found["value"]),
        growth=-np.inf if growth is None else growth,
        swing=found["swing"],
        frequency=np.inf if frequency is None else frequency,
        damping=found["damping"],
    )


def _path(file: str | PathLike[str] | None) -> str | None:
    return None if file is None else fspath(file)


def _names(what: str, names: Iterable[str]) -> list[str]:
    if isinstance(names, str):
        raise RequestError(f"'{what}' must be a list of names, not a single text")
    return list(names)


def _trim(
    numbers: Mapping[str, Wanted] | None,
    kind: str,
    vehicle: str,
    speed_of: str | None,
    prefer: str,
) -> dict[str, Any]:
    def plain(name: str, wanted: Any) -> Any:
        try:
            limits = [float(wanted)] if np.ndim(wanted) == 0 else [float(w) for w in wanted]
        except (TypeError, ValueError):
            limits = []
        if len(limits) not in (1, 2) or not np.isfinite(limits).all():
            raise RequestError(f"'{name}' is a number or a pair of limits, not {wanted!r}")
        return limits[0] if len(limits) == 1 else limits

    return {
        "kind": kind,
        "vehicle": vehicle,
        "numbers": {name: plain(name, wanted) for name, wanted in (numbers or {}).items()},
        "speed_of": speed_of,
        "prefer": prefer,
    }


def _trimmed(found: dict[str, Any], file: str | None) -> Trim:
    numbers, flight = found["numbers"], found["flight"]
    return Trim(
        **{
            **found,
            "numbers": {number["name"]: number["value"] for number in numbers},
            "flight": {number["name"]: number["value"] for number in flight},
            "units": {number["name"]: number["unit"] for number in [*flight, *numbers]},
            "limits": {own["name"]: own["limit"] for own in numbers if own["limit"]},
            "left": {left["name"]: left["value"] for left in found["left"]},
        },
        file=file,
    )
