"""Steady flights, linear models and sweeps."""

from __future__ import annotations

import json
import os
import signal
import threading
import time
from pathlib import Path

import numpy as np
import pytest

import rustaerial
from rustaerial import RequestError, Simulation

QUADROTOR = rustaerial.example("quadrotor.xml")
TILT_ROTOR = rustaerial.example("tilt_rotor.xml")


def test_a_hover_stays_where_it_is(tmp_path: Path) -> None:
    simulation = Simulation(QUADROTOR, copies=2)
    file = tmp_path / "hover.json"
    hover = simulation.trim(begin=True, file=file)
    assert hover.is_steady and hover.outcome == "steady" and hover.limiting is None
    assert hover.file == str(file) and hover.limits == {}
    assert hover.numbers["m1"] == pytest.approx(1.2 * 9.81 / 4, rel=1e-6)
    assert hover.units["m1"] == "N" and hover.flight["speed"] == 0
    height = simulation["body/chassis/position/z"]
    assert simulation.run(1.0).failures == []
    assert simulation.read_copies("body/chassis/position/z") == pytest.approx([height] * 2)

    again = Simulation(QUADROTOR, start=file)
    again.run(1.0)
    assert again["body/chassis/position/z"] == simulation["body/chassis/position/z"]


def test_what_is_impossible_is_an_answer(tmp_path: Path) -> None:
    simulation = Simulation(QUADROTOR)
    before = simulation["body/chassis/position"]
    file = tmp_path / "no.json"
    fast = simulation.trim({"speed": 500}, begin=True, file=file)
    assert not fast.is_steady and fast.message and fast.file is None
    assert not file.exists()
    assert np.array_equal(simulation["body/chassis/position"], before)  # type: ignore[arg-type]


def test_a_linear_model(tmp_path: Path) -> None:
    simulation = Simulation(QUADROTOR)
    file = tmp_path / "hover.npz"
    linear = simulation.linearize(outputs=["altitude"], file=file)
    assert linear.a.shape == (len(linear.states),) * 2
    assert linear.b.shape == (len(linear.states), 4) and linear.inputs == ["m1", "m2", "m3", "m4"]
    assert linear.c.shape == (1, len(linear.states)) and linear.d.shape == (1, 4)
    assert linear.timestep is None and linear.trim is not None and linear.trim.is_steady
    assert linear.input_values == pytest.approx([1.2 * 9.81 / 4] * 4, rel=1e-6)
    assert np.abs(linear.drift).max() < 1e-8
    values = np.sort_complex(np.array([mode.value for mode in linear.modes]))
    assert values == pytest.approx(np.sort_complex(np.linalg.eigvals(linear.a)), abs=1e-5)
    with np.load(file) as saved:
        assert np.array_equal(saved["A"], linear.a) and np.array_equal(saved["B"], linear.b)

    # The rotors of this drone reach their speed in one step, and JSON has no infinite numbers.
    modes = simulation.linearize(steps=1).modes
    gone = [mode for mode in modes if mode.value == 0]
    assert len(gone) == 4 and not any(mode.growth > 1e-3 for mode in modes)
    assert all(mode.growth == -np.inf and mode.frequency == np.inf for mode in gone)

    sampled = simulation.linearize(sampled=0.02, around_trim=False)
    assert sampled.timestep == 0.02 and sampled.trim is None


def test_the_corridor_of_a_tilt_rotor(tmp_path: Path) -> None:
    simulation = Simulation(TILT_ROTOR)
    speeds, tilts = np.linspace(0, 16, 5), np.radians([0, 30])
    file = tmp_path / "corridor.csv"
    corridor = simulation.sweep(
        {"speed": speeds, "tilt_servo": tilts}, {"angle of attack": (-0.15, 0.15)}, file=file
    )
    assert corridor.is_steady.shape == corridor.power.shape == (5, 2)
    assert list(corridor.axes) == ["speed", "tilt_servo"]
    # With tilted rotors and a level hull, it must fly fast enough for the wing to carry it.
    assert corridor.is_steady[:, 0].all()
    assert corridor.is_steady[:, 1].tolist() == [False] * 4 + [True]
    assert corridor.marks[0].tolist() == ["steady", "upper limit of angle of attack"]
    assert corridor.power[4, 1] < corridor.power[0, 0] / 4
    assert corridor.numbers["front_left"].shape == (5, 2)
    assert len(file.read_text().splitlines()) == 1 + 10


def test_mistakes() -> None:
    simulation = Simulation(QUADROTOR)
    with pytest.raises(RequestError, match="sped"):
        simulation.trim({"sped": 3})
    with pytest.raises(RequestError, match="a pair of limits"):
        simulation.trim({"speed": (1, 2, 3)})  # type: ignore[dict-item]
    with pytest.raises(RequestError, match="a pair of limits"):
        simulation.trim({"speed": float("nan")})
    with pytest.raises(RequestError):
        simulation.trim(kind="sideways")  # type: ignore[arg-type]
    with pytest.raises(RequestError, match="list of names"):
        simulation.linearize(states="pitch")
    with pytest.raises(RequestError):
        simulation.sweep({})


@pytest.mark.skipif(os.name == "nt", reason="a program cannot send itself Ctrl-C there")
def test_ctrl_c_ends_a_sweep() -> None:
    simulation = Simulation(TILT_ROTOR)
    began = time.monotonic()
    timer = threading.Timer(0.3, os.kill, (os.getpid(), signal.SIGINT))
    timer.start()
    try:
        with pytest.raises(KeyboardInterrupt):
            # Takes minutes to the end.
            simulation.sweep(
                {"speed": np.linspace(0, 16, 300), "tilt_servo": np.linspace(0, 1.5, 300)},
                prefer="power",
            )
    finally:
        timer.cancel()
    assert time.monotonic() - began < 60
    assert simulation.trim().is_steady


def test_episodes_begin_in_a_cruise() -> None:
    trim = {"term": "start_trim", "numbers": {"speed": [8, 16]}, "points": 3, "heading": [-3, 3]}
    task = {
        "model": str(TILT_ROTOR),
        "action": "motor",
        "random": [{**trim, "find": {"tilt_servo": [0, 1.6]}, "prefer": "power"}],
        "observation": ["velocity", "last_action"],
        "time_limit": 10,
    }
    batches = [rustaerial.Batch(task, envs=32, threads=n, dtype="float64") for n in (1, 3)]
    begin = batches[0].observations.copy()
    assert np.array_equal(begin, batches[1].observations)
    speeds = np.linalg.norm(begin[:, 0, :3], axis=1)
    assert sorted(set(speeds.round(6))) == [8, 12, 16]
    for _ in range(10):
        batches[0].step(batches[0].observations[:, :, -5:])
    assert batches[0].observations == pytest.approx(begin, abs=1e-6)

    task["random"] = [{**trim, "numbers": {"speed": 80}}]
    with pytest.raises(rustaerial.TaskError, match="no steady state"):
        rustaerial.Batch(task)


def test_the_numbers_are_those_of_the_command_line() -> None:
    """`crates/rustaerial-cli/tests/analysis.rs` compares the command line with the same file, and
    that with the tools for assistants."""
    file = Path(__file__).parents[2] / "rustaerial-cli" / "tests" / "data" / "steady.json"
    expected = json.loads(file.read_text("utf-8"))
    simulation = Simulation(TILT_ROTOR)
    flight = {"speed": 9, "climb angle": np.radians(5), "tilt_servo": 0.3}
    trim = simulation.trim(flight)
    assert list(trim.numbers) == [number["name"] for number in expected["numbers"]]
    numbers = [number["value"] for number in expected["numbers"]]
    near = {"rel": 1e-6, "abs": 1e-7}
    assert list(trim.numbers.values()) == pytest.approx(numbers, **near)
    assert trim.power == pytest.approx(expected["power"], **near)
    linear = simulation.linearize(flight)
    assert linear.states == [state["name"] for state in expected["states"]]
    assert linear.inputs == [entry["name"] for entry in expected["inputs"]]
    assert linear.a == pytest.approx(np.array(expected["a"]), **near)
    assert linear.b == pytest.approx(np.array(expected["b"]), **near)
    corridor = simulation.sweep(
        {"speed": [0, 8, 16], "tilt_servo": [0, 0.5]}, {"angle of attack": (-0.15, 0.15)}
    )
    assert corridor.is_steady.ravel().tolist() == expected["is_steady"]
