"""The programs of `training`: not whether PPO is good, but whether they tell it the truth."""

from __future__ import annotations

import csv
import json
import sys
import tomllib
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import VecNormalize

import rustaerial

TRAINING = Path(__file__).parents[3] / "training"
sys.path.insert(0, str(TRAINING))

import evaluate  # noqa: E402
import train  # noqa: E402

SETTINGS = sorted(TRAINING.glob("*.toml"))
RESULTS = sorted(path.parent for path in TRAINING.glob("results/*/*/policy.npz"))


def small(settings: Path) -> dict[str, Any]:
    """The settings of a real training, with little work."""
    read = tomllib.loads(settings.read_text("utf-8"))
    # That many vehicles learn.
    read["envs"] = 32 // len(rustaerial.Batch(read["task"]).agents)
    read["ppo"] |= {"n_steps": 16, "batch_size": 256, "n_epochs": 2}
    return read


@pytest.mark.parametrize("settings", SETTINGS, ids=lambda path: path.stem)
def test_a_training_writes_all_that_is_needed_to_repeat_it(settings: Path, tmp_path: Path) -> None:
    wanted = small(settings)
    policy = train.train(wanted, 3, tmp_path, steps=1024)
    about = json.loads((tmp_path / "settings.json").read_text("utf-8"))
    assert about["seed"] == 3 and about["training"] == wanted
    assert about["full_task"]["model"].endswith(".xml") and "/" not in about["full_task"]["model"]
    with (tmp_path / "curve.csv").open() as file:
        rows = list(csv.DictReader(file))
    assert rows[-1]["time/total_timesteps"] == "1024" and float(rows[0]["test/seconds"]) > 0
    loaded = evaluate.Policy.load(tmp_path / "policy.npz")
    judge = {"episodes": 20, "seed": 5}
    found = [
        evaluate.evaluate(p, wanted["task"], wanted["success"], **judge) for p in (policy, loaded)
    ]
    assert found[0] == found[1]
    assert sum(found[0]["reasons"].values()) == 20


def test_the_saved_policy_acts_like_the_trained_one() -> None:
    settings = small(TRAINING / "hover.toml")
    environments = train.Environments(settings, seed=1, threads=1)
    normal = VecNormalize(environments)
    model = PPO("MlpPolicy", normal, seed=1, device="cpu", **train.schedule(settings["ppo"]))
    model.learn(1024)
    seen = environments.batch.observations[:, 0]
    expected, _ = model.predict(normal.normalize_obs(seen), deterministic=True)
    acted = np.clip(train.policy_of(model, normal)(seen), -1, 1)
    assert np.allclose(acted, expected, atol=1e-5)


def test_lessons_change_only_the_training(tmp_path: Path) -> None:
    settings = small(TRAINING / "race.toml")
    real = rustaerial.load_task("race")
    first, second, none = (train.stage(settings, done) for done in (0.0, 0.5, 1.0))
    assert first != second and none is None
    assert train.taught(settings, none) == real
    assert train.taught(settings, second) == real | {"time_limit": 5}
    thick = train.taught(settings, first)
    changed = [a["term"] for a, b in zip(thick["random"], real["random"], strict=True) if a != b]
    assert changed == ["air"]
    assert thick | {"random": real["random"]} == real | {"time_limit": 5}

    flown = []

    class Watched(train.Environments):
        def fly(self, task: rustaerial.TaskLike) -> None:
            super().fly(task)
            flown.append(self.batch.task)

    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(train, "Environments", Watched)
        train.train(settings, 1, tmp_path, steps=5 * 512)
    assert len(flown) == 2 and flown[0]["random"] != flown[1]["random"]
    about = json.loads((tmp_path / "settings.json").read_text("utf-8"))
    assert about["full_task"]["time_limit"] == 15


def test_the_noise_falls_as_the_settings_say(tmp_path: Path) -> None:
    settings = small(TRAINING / "hover.toml") | {"most_log_std": [-1.0, -4.0]}
    train.train(settings, 1, tmp_path, steps=5120)
    with (tmp_path / "curve.csv").open() as file:
        noise = [float(row["train/std"]) for row in csv.DictReader(file) if row["train/std"]]
    # The limit holds when a round of flights begins, and PPO changes the noise a little after.
    assert noise[0] > 0.2 and noise[-1] < 0.05


def test_ppo_is_told_the_last_observation_and_the_time_limit() -> None:
    environments = train.Environments(small(TRAINING / "hover.toml"), seed=1, threads=1)
    environments.reset()
    batch, ends = environments.batch, set()
    actions = np.zeros((32, 4), np.float32)
    # Half of them hover until the time is over.
    actions[::2] = batch.task["action"]["start"]
    for _ in range(600):
        observations, rewards, over, infos = environments.step(actions)
        assert np.array_equal(observations, batch.observations[:, 0])
        assert not np.shares_memory(rewards, batch.rewards)
        for env, info in enumerate(infos):
            assert bool(info) == over[env]
            if info:
                last = info["terminal_observation"]
                assert np.array_equal(last, batch.final_observations[env, 0])
                assert info["TimeLimit.truncated"] == batch.timed_out[env]
                ends.add(info["TimeLimit.truncated"])
    assert ends == {True, False}


def constant(action: list[float]) -> evaluate.Policy:
    """A policy that does the same whatever it sees in `hover`."""
    nothing = np.zeros(18, np.float32)
    weight = np.zeros((len(action), 18), np.float32)
    offset = np.array(action, np.float32)
    return evaluate.Policy(nothing, nothing + 1, np.float32(10), [weight], [offset])


def test_each_of_several_vehicles_counts_as_an_environment() -> None:
    settings = {"task": "formation", "envs": 2}
    environments = train.Environments(settings, seed=1, threads=1)
    batch = rustaerial.Batch("formation", 2, seed=1)
    batch.reset()
    assert environments.num_envs == 64
    assert np.array_equal(environments.reset(), batch.observations.reshape(64, -1))
    random = np.random.default_rng(1)
    for _ in range(90):
        # So slow that all episodes last to the time limit.
        actions = random.uniform(-0.05, 0.05, (64, 4))
        seen, rewards, over, infos = environments.step(actions)
        batch.step(actions.reshape(2, 32, 4))
        assert np.array_equal(seen, batch.observations.reshape(64, -1))
        assert np.array_equal(rewards, batch.rewards.reshape(-1))
        assert over.reshape(2, 32).all(axis=1).tolist() == batch.timed_out.tolist()
        for number in np.flatnonzero(over):
            env, agent = divmod(int(number), 32)
            last = batch.final_observations[env, agent]
            assert np.array_equal(infos[number]["terminal_observation"], last)
            assert infos[number]["episode"]["r"] == batch.final_returns[env, agent]
            assert infos[number]["TimeLimit.truncated"]
    assert batch.episodes.tolist() == [2, 2]


def test_all_vehicles_have_to_succeed() -> None:
    def fly(lost: list[int]) -> bool:
        batch = rustaerial.Batch("formation", 1, seed=1, autoreset="disabled")
        names = [field.name for field in batch.observation_fields]
        place = names.index("target_offset/x")
        grid, own = names.index("velocity_offset/x"), names.index("velocity/x")
        wanted = {"observation": "target_offset", "at_most": 0.2, "after": 5.0}
        judge = evaluate.Success(batch, wanted)
        flying = np.ones(1, np.bool_)
        while flying.any():
            seen = batch.observations[0]
            speed = 1.5 * seen[:, place : place + 3]
            speed += seen[:, grid : grid + 3] + seen[:, own : own + 3]
            # These stop half a metre above their places.
            speed[lost, 2] += 0.75
            batch.step(np.pad(speed / 1.5, ((0, 0), (0, 1))).clip(-1, 1)[None])
            judge.look(flying)
            flying &= ~(batch.ended | batch.timed_out)
        return bool(judge.result()[0])

    assert fly([])
    assert not fly([17])


def test_success_is_judged_from_the_whole_episode() -> None:
    task = rustaerial.load_task("hover")
    hold, fall = constant([-0.264] * 4), constant([-1.0] * 4)
    near: dict[str, Any] = {"observation": "target_offset"}
    earns: dict[str, Any] = {"reward": "closeness"}
    # It begins at the target and sinks slowly.
    task["random"] = []
    for policy, wanted, expected in [
        (hold, {**near, "at_most": 2, "after": 0.0}, 1),
        (hold, {**near, "at_most": 1e-6, "after": 0.0}, 0),
        (hold, {**earns, "at_least": 0}, 1),
        (hold, {**earns, "at_least": 1e6}, 0),
        (hold, {**earns, "at_least": 0, "after": 1.0}, 1),
        (hold, {**earns, "at_least": 1.1, "after": 1.0}, 0),
        # Who hits the ground fails, even if it has done enough before, or before it counts.
        (fall, {**earns, "at_least": 1}, 0),
        (fall, {**near, "at_most": 2, "after": 4.0}, 0),
    ]:
        found = evaluate.evaluate(policy, task, wanted, episodes=10)
        assert found["success"] == expected, wanted


def test_a_more_exact_simulation_differs_only_in_its_steps() -> None:
    exact = evaluate.more_exact("race")
    before = dict(rustaerial.Batch("race", 1).task)
    batch = rustaerial.Batch(exact, 1)
    assert batch.action_time == pytest.approx(0.01)
    changed = {name for name in before if before[name] != batch.task[name]}
    assert changed == {"integrator", "timestep", "steps_per_action"}


@pytest.mark.parametrize("name", ["evaluation.json", "fresh.json"])
def test_the_check_notices_other_numbers(name: str, tmp_path: Path, monkeypatch: Any) -> None:
    published = RESULTS[0]
    for file in ("settings.json", "evaluation.json", "fresh.json", "policy.npz"):
        (tmp_path / file).write_bytes((published / file).read_bytes())
    monkeypatch.setattr(sys, "argv", ["evaluate.py", "--check", str(tmp_path)])
    evaluate.main()
    loaded = json.loads((tmp_path / name).read_text("utf-8"))
    (tmp_path / name).write_text(json.dumps(loaded | {"return": -1.0}), "utf-8")
    with pytest.raises(SystemExit, match=f"not as published: .*{name}"):
        evaluate.main()


def test_another_processor_may_differ_by_chance_and_not_by_more() -> None:
    race = {"episodes": 1000, "success": 0.94, "return": 110.0, "return_deviation": 20.0}
    perfect = race | {"success": 1.0, "return_deviation": 0.0}

    def is_other(published: dict[str, Any], **found: float) -> tuple[bool, bool]:
        there = published | found
        return (
            evaluate.differs(there, published),
            evaluate.differs(there, published, other_processor=True),
        )

    assert is_other(race) == (False, False)
    # Two sets of 1,000 such races differ by 1.1 points in one standard deviation, and their
    # returns by 0.9.
    assert is_other(race, success=0.956) == (True, False)
    assert is_other(race, success=0.90) == (True, True)
    assert is_other(race, **{"return": 112.0}) == (True, False)
    assert is_other(race, **{"return": 106.0}) == (True, True)
    # Where nothing fails, there is hardly any chance.
    assert is_other(perfect) == (False, False)
    assert is_other(perfect, success=0.985) == (True, True)


@pytest.mark.parametrize("folder", RESULTS, ids=lambda path: f"{path.parent.name}-{path.name}")
def test_a_published_policy_still_flies(folder: Path) -> None:
    about = json.loads((folder / "settings.json").read_text("utf-8"))
    settings = about["training"]
    # Trained with what is published, for the task as it is now.
    assert settings == tomllib.loads((TRAINING / f"{folder.parent.name}.toml").read_text("utf-8"))
    assert (about["seed"], about["steps"]) == (int(folder.name), settings["steps"])
    task = dict(rustaerial.Batch(settings["task"], 1).task)
    assert about["full_task"] == task | {"model": Path(task["model"]).name}
    published = json.loads((folder / "evaluation.json").read_text("utf-8"))
    policy = evaluate.Policy.load(folder / "policy.npz")
    # The first of the published episodes. `evaluate.py --check` flies all of them, which the
    # workflow does after these tests.
    few = 100
    found = evaluate.evaluate(
        policy, settings["task"], settings["success"], episodes=few, seed=published["seed"]
    )
    # So few differ from all by chance, for which three standard deviations are allowed.
    rate = published["success"]
    assert abs(found["success"] - rate) <= 0.01 + 3 * (rate * (1 - rate) / few) ** 0.5
    chance = 3 * published["return_deviation"] / few**0.5
    assert abs(found["return"] - published["return"]) <= 0.01 * published["return"] + chance
