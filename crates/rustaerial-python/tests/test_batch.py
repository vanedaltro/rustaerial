"""Tasks, terms written in Python, and messages."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rustaerial
from rustaerial import Batch, EndTerm, Inputs, ObservationTerm, RewardTerm


def test_results_do_not_depend_on_threads(short: dict[str, Any]) -> None:
    batches = [Batch(short, envs=50, threads=threads, seed=4) for threads in (1, 3)]
    random = np.random.default_rng(0)
    for _ in range(60):
        actions = random.uniform(-1, 1, batches[0].actions.shape)
        for batch in batches:
            batch.step(actions)
        assert np.array_equal(batches[0].observations, batches[1].observations)
        assert np.array_equal(batches[0].reasons, batches[1].reasons)
    assert batches[0].episodes.min() > 0


def test_a_policy_replaces_a_channel_of_an_aircraft() -> None:
    task = {
        "model": str(rustaerial.example("aircraft/courier/courier.xml")),
        "action": {
            "term": "properties",
            "names": ["fcs/elevator-pos-rad"],
            "off": ["hold/pitch-is-on"],
            "low": -0.4,
            "high": 0.4,
        },
        "random": [
            {"term": "start_place", "places": [[0, 0, 120, 40]]},
            {"term": "start_speed", "speed": 14},
        ],
        "observation": ["attitude", "velocity", "turn_rate"],
        "steps_per_action": 2,
        "time_limit": 60,
    }
    batch = Batch(task, envs=4)
    assert batch.actions.shape == (4, 1, 1)
    # The elevator stays in the middle, and the channels for roll, yaw and speed go on.
    for _ in range(600):
        batch.step(np.zeros(batch.actions.shape))
    names = [field.name for field in batch.observation_fields]
    seen = dict(zip(names, batch.observations[:, 0].T, strict=True))
    speed = np.linalg.norm([seen[f"velocity/{axis}"] for axis in "xyz"], axis=0)
    assert speed == pytest.approx(15.24, abs=0.5)  # 50 ft/s
    assert (seen["attitude/z_z"] > 0.99).all() and (batch.episodes == 0).all()


def test_wind_turbulence_and_gusts(short: dict[str, Any]) -> None:
    """In a model that has none of them."""
    air = [
        {"term": "wind", "speed": [2, 8]},
        {"term": "turbulence", "wind_speed": [5, 15]},
        {"term": "gust", "speed": [5, 10], "time": [0, 0.1], "rise": 0.05},
        {"term": "weather", "temperature_offset": [-20, 20]},
    ]
    still = {**short, "random": []}
    drifts = []
    for random in [[], *([term] for term in air), air]:
        batch = Batch({**still, "random": random}, envs=40, seed=3)
        actions = np.full(batch.actions.shape, -0.264)
        for _ in range(20):
            batch.step(actions)
        names = [field.name for field in batch.observation_fields]
        drifts.append(batch.observations[:, 0, names.index("velocity/x")].std())
    # Without, all do the same. Warm air only carries less. Each of the others pushes to the sides.
    assert drifts[0] < 1e-6 and drifts[4] < 1e-6
    assert min(drifts[1], drifts[2], drifts[3]) > 1e-3
    assert drifts[5] > drifts[1]
    with pytest.raises(rustaerial.TaskError, match="severity"):
        Batch({**still, "random": [{"term": "turbulence", "severity": 9}]}, envs=1)


def test_reset_and_save(short: dict[str, Any]) -> None:
    batch = Batch(short, envs=5, seed=1)
    first = batch.observations.copy()
    assert len(np.unique(first[:, 0, 0])) == 5
    for _ in range(3):
        batch.step()
    saved, middle = batch.save(), batch.observations.copy()
    batch.reset()
    assert (batch.episodes == 1).all() and not np.array_equal(batch.observations, first)
    batch.reset(1)
    assert np.array_equal(batch.observations, first)
    batch.restore(saved)
    assert np.array_equal(batch.observations, middle)
    batch.reset_some(np.arange(5) < 2, seeds=[1] * 5)
    assert np.array_equal(batch.observations[:2], first[:2])
    assert np.array_equal(batch.observations[2:], middle[2:])
    with pytest.raises(rustaerial.RequestError, match="another 'dtype'"):
        Batch(short, envs=5, dtype="float64").restore(saved)
    with pytest.raises(rustaerial.RequestError, match="of another task"):
        Batch({**short, "time_limit": 0.4}, envs=5).restore(saved)


def test_terms_in_python_equal_the_built_in_ones(short: dict[str, Any]) -> None:
    calls: list[Any] = []

    def velocity(inputs: Inputs) -> Any:
        calls.append(None if inputs.started is None else inputs.started.copy())
        assert inputs["velocity"].shape == (30, 1, 3)
        return inputs["velocity"]

    terms = [
        ObservationTerm("own_velocity", velocity, ["velocity"], [("x", "m/s"), "y", "z"]),
        RewardTerm(
            "own_far",
            lambda i: np.square(i["offset"]).sum(-1),
            [{"term": "target_offset", "name": "offset"}],
        ),
        EndTerm(
            "own_end",
            lambda i: np.linalg.norm(i["target_offset"], axis=-1) > 0.6,
            ["target_offset"],
        ),
    ]
    own = {
        **short,
        "observation": ["target_offset", "own_velocity"],
        "reward": [{"term": "own_far", "weight": -2}],
        "end": ["own_end"],
    }
    built_in = {**short, "observation": ["target_offset", "velocity"]}
    ours, theirs = Batch(own, 30, terms=terms), Batch(built_in, 30)
    assert [field.name for field in ours.observation_fields[3:]] == [
        "own_velocity/x",
        "own_velocity/y",
        "own_velocity/z",
    ]
    assert ours.observation_fields[3].unit == "m/s"
    for _ in range(60):
        ours.step()
        theirs.step()
        assert np.array_equal(ours.observations, theirs.observations)
        assert np.array_equal(ours.ended, theirs.ended)
    offset = ours.final_observations if ours.ended.all() else ours.observations
    going = ~ours.started
    expected = -2 * np.square(offset[..., :3]).sum(-1)
    assert np.allclose(ours.rewards[going], expected[going], rtol=1e-5)
    # Whole batches: once for each step, and again only if episodes began.
    assert sum(started is None for started in calls) == 60
    assert any(started is not None and 0 < started.sum() < 30 for started in calls)


def test_a_term_that_fails_is_the_cause_and_a_reset_helps(short: dict[str, Any]) -> None:
    is_bad = False

    def reward(inputs: Inputs) -> Any:
        if is_bad:
            raise ZeroDivisionError("my mistake")
        return np.zeros((4, 1))

    batch = Batch({**short, "reward": ["mine"]}, 4, terms=[RewardTerm("mine", reward)])
    batch.step()
    is_bad = True
    with pytest.raises(rustaerial.EngineError, match="'mine'.*my mistake") as caught:
        batch.step()
    assert isinstance(caught.value.__cause__, ZeroDivisionError)
    for call in (batch.step, batch.save):
        with pytest.raises(rustaerial.EngineError, match="reset all environments first"):
            call()
    is_bad = False
    batch.reset()
    batch.step()


def test_a_term_cannot_step_its_own_batch(short: dict[str, Any]) -> None:
    batches: list[Batch] = []

    def reward(inputs: Inputs) -> Any:
        for batch in batches:
            batch.step()
        return np.zeros((1, 1))

    batches.append(Batch({**short, "reward": ["mine"]}, terms=[RewardTerm("mine", reward)]))
    with pytest.raises(rustaerial.EngineError, match="another call is still running"):
        batches[0].step()


def test_ctrl_c_in_a_term_stays_what_it_is(short: dict[str, Any]) -> None:
    def reward(inputs: Inputs) -> Any:
        raise KeyboardInterrupt

    batch = Batch({**short, "reward": ["mine"]}, terms=[RewardTerm("mine", reward)])
    with pytest.raises(KeyboardInterrupt):
        batch.step()


def test_mistakes_have_fitting_exceptions_and_messages(short: dict[str, Any]) -> None:
    wrong_shape = RewardTerm("mine", lambda _: np.zeros(3))
    for make, kind, text in [
        (lambda: Batch({**short, "time_limt": 1}), ValueError, "unknown setting 'time_limt'"),
        (lambda: Batch({**short, "reward": ["closenes"]}), ValueError, "mean 'closeness'"),
        (lambda: Batch({**short, "model": "nix.xml"}), ValueError, "nix.xml"),
        (lambda: Batch({**short, "time_limit": np.float32(-1)}), ValueError, "time_limit"),
        (lambda: Batch({**short, "contact": None}), ValueError, "task: 'contact' is None; leave"),
        (
            lambda: Batch({**short, "time_limit": np.nan}),
            ValueError,
            "'time_limit' must be a f.*nan",
        ),
        (
            lambda: Batch({**short, "reward": ["alive", {"term": "speed", "weight": -np.inf}]}),
            rustaerial.TaskError,
            "'reward' 2: 'weight' must be a finite number, not -inf",
        ),
        (
            lambda: Batch({**short, "action": {"term": "rates", "most_rate": (1, None, 1)}}),
            rustaerial.TaskError,
            "'action': 'most_rate' 2 is None",
        ),
        (lambda: Batch({**short, "name": {1}}), rustaerial.TaskError, "'name' cannot be {1}"),
        (lambda: Batch({**short, "steps_per_action": 2**32 - 1}), ValueError, "from 1 to 10000"),
        (lambda: Batch("hovr"), FileNotFoundError, "there is no task 'hovr'"),
        (lambda: Batch("nix.toml"), FileNotFoundError, "nix.toml"),
        (lambda: Batch(short, 0), ValueError, "'envs' must be a whole number from 1"),
        (lambda: Batch(short, seed=-1), ValueError, "'seed' must be"),
        (lambda: Batch(short, autoreset="never"), ValueError, "'same_step', 'next_step'"),  # type: ignore[arg-type]
        (lambda: Batch(short, dtype="float16"), ValueError, "'float32' or 'float64'"),  # type: ignore[arg-type]
        (lambda: Batch(short).step(np.zeros(3)), ValueError, r"shape \(1, 1, 4\), not \(3,\)"),
        (lambda: Batch(short).reset_some([True, True]), ValueError, "2 values"),
        (lambda: Batch(short).reset_some([1]), ValueError, "True or False"),
        (
            lambda: Batch({**short, "reward": ["mine"]}, terms=[wrong_shape]).step(),
            RuntimeError,
            r"shape \(1, 1\).*not \(3,\)",
        ),
        (lambda: rustaerial.example("quadrotr.xml"), FileNotFoundError, "mean 'quadrotor.xml'"),
    ]:
        with pytest.raises(kind, match=text):
            make()  # type: ignore[no-untyped-call]


def test_a_task_file_names_its_model_relative_to_itself(tmp_path: Path) -> None:
    model = rustaerial.example("quadrotor.xml").read_text("utf-8")
    (tmp_path / "models").mkdir()
    (tmp_path / "models/drone.xml").write_text(model, "utf-8")
    task = {**rustaerial.load_task("hover"), "model": "models/drone.xml"}
    (tmp_path / "task.json").write_text(json.dumps(task), "utf-8")
    batch = Batch(tmp_path / "task.json", 2)
    assert Path(batch.task["model"]) == (tmp_path / "models/drone.xml").resolve()
    # The complete task gives the same environments again.
    assert np.array_equal(Batch(batch.task, 2).observations, batch.observations)
    assert batch.task["reward"][0]["weight"] == 1


def test_fields_say_what_the_numbers_mean() -> None:
    batch = Batch("hover")
    assert batch.observation_fields[0].name == "target_offset/x"
    assert [field.low for field in batch.action_fields] == [-1] * 4
    assert batch.reason_names[:3] == ["running", "time_limit", "not_finite"]
    assert batch.action_time == pytest.approx(0.01)
