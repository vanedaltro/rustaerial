"""The official checkers of the learning libraries, on every task."""

from __future__ import annotations

import warnings
from typing import Any

import gymnasium
import numpy as np
import pettingzoo
import pytest
from gymnasium.utils.env_checker import check_env
from gymnasium.vector import AutoresetMode, SyncVectorEnv
from pettingzoo.test import parallel_api_test, parallel_seed_test
from stable_baselines3.common.env_checker import check_env as check_env_of_sb3

import rustaerial
from rustaerial.gymnasium import RustaerialEnv, RustaerialVectorEnv, name_of
from rustaerial.pettingzoo import RustaerialParallelEnv

TASKS = rustaerial.tasks()
MODES = list(AutoresetMode)


def agents(task: str) -> int:
    return len(rustaerial.Batch(task).agents)


SINGLE = [task for task in TASKS if agents(task) == 1]
# These say only that observations have no limits, and what range Gymnasium recommends.
KNOWN = ["infinity. This is probably too", "we recommend using a symmetric and normalized"]


def unexpected(caught: list[warnings.WarningMessage]) -> list[str]:
    texts = [str(warning.message) for warning in caught]
    return [text for text in texts if not any(known in text for known in KNOWN)]


def test_there_are_tasks() -> None:
    assert "hover" in SINGLE


@pytest.mark.parametrize("task", SINGLE)
def test_gymnasium_accepts_the_environment(task: str) -> None:
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        env = gymnasium.make(name_of(task))
        check_env(env.unwrapped)
        check_env_of_sb3(env.unwrapped)
    assert not unexpected(caught)


@pytest.mark.parametrize("task", TASKS)
def test_pettingzoo_accepts_the_environment(task: str) -> None:
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        parallel_api_test(pettingzoo.make("parallel", name_of(task)), num_cycles=1000)
        parallel_seed_test(lambda: pettingzoo.make("parallel", name_of(task)), num_cycles=300)
    assert not unexpected(caught)


@pytest.mark.parametrize("level", ["motor", "rates", "attitude", "velocity", "position"])
@pytest.mark.parametrize("task", TASKS)
def test_every_task_works_with_every_action_level(task: str, level: str) -> None:
    changed = {**rustaerial.load_task(task), "action": level}
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        # Gymnasium has no environments with several agents.
        if task in SINGLE:
            env = RustaerialEnv(changed)
            check_env(env)
            check_env_of_sb3(env)
        parallel_api_test(RustaerialParallelEnv(changed), num_cycles=300)
        parallel_seed_test(lambda: RustaerialParallelEnv(changed), num_cycles=100)
    # Without a name in a registry there is nothing to make it again from.
    assert not [text for text in unexpected(caught) if "spec" not in text]
    batch = rustaerial.Batch(changed, 16, seed=1)
    reasons = set()
    for _ in range(100):
        batch.step()
        reasons |= {batch.reason_names[reason] for reason in batch.reasons}
    assert "not_finite" not in reasons
    if level in ("velocity", "position"):
        # The controllers keep the drone in the air. A target that moves can still leave it, and
        # some episodes have less than 100 actions.
        allowed = {"running", "too_far", "time_limit"}
        if level == "position" and task not in SINGLE:
            # These actions of zero send all vehicles to the same point, where they meet.
            allowed.add("touching")
        assert reasons <= allowed


@pytest.mark.parametrize("mode", MODES)
@pytest.mark.parametrize("task", SINGLE)
def test_gymnasium_makes_the_vector_environment(task: str, mode: AutoresetMode) -> None:
    """Gymnasium has no checker for these. So this has what its own say about them, and the
    next test compares with its own."""
    with warnings.catch_warnings(record=True) as caught:
        warnings.simplefilter("always")
        envs = gymnasium.make_vec(name_of(task), num_envs=5, autoreset_mode=mode)
        # A wrapper of Gymnasium that looks at every episode.
        wrapped = gymnasium.wrappers.vector.RecordEpisodeStatistics(envs)
    assert not unexpected(caught)
    assert envs.metadata["autoreset_mode"] is mode
    own = SyncVectorEnv([lambda: RustaerialEnv(task)] * 5)
    assert envs.num_envs == 5
    for space in (
        "observation_space",
        "action_space",
        "single_observation_space",
        "single_action_space",
    ):
        assert getattr(envs, space) == getattr(own, space), space
    observations, infos = wrapped.reset(seed=1)
    assert observations in envs.observation_space and infos == {}
    envs.action_space.seed(1)
    for _ in range(20):
        observations, rewards, ended, timed_out, infos = wrapped.step(envs.action_space.sample())
        assert observations in envs.observation_space
        assert rewards.shape == ended.shape == timed_out.shape == (5,)
        assert ended.dtype == timed_out.dtype == np.bool_
        if mode is AutoresetMode.DISABLED and (ended | timed_out).any():
            wrapped.reset(options={"reset_mask": ended | timed_out})
    again, _ = envs.reset(seed=1)
    assert np.array_equal(again, envs.reset(seed=1)[0])
    envs.close()
    envs.close()


def same(ours: Any, theirs: Any) -> None:
    if isinstance(theirs, tuple):
        for mine, other in zip(ours, theirs, strict=True):
            same(mine, other)
    elif isinstance(theirs, dict):
        assert ours.keys() == theirs.keys()
        for key in theirs:
            same(ours[key], theirs[key])
    elif isinstance(theirs, np.ndarray) and theirs.dtype == object and theirs[0] is not None:
        same(ours[0], theirs[0])
    elif isinstance(theirs, np.ndarray) and theirs.dtype != object:
        assert np.array_equal(ours, theirs)
    else:
        assert np.all(ours == theirs)


@pytest.mark.parametrize("mode", MODES)
def test_the_vector_environment_equals_that_of_gymnasium(
    short: dict[str, Any], mode: AutoresetMode
) -> None:
    ours = RustaerialVectorEnv(short, 1, autoreset_mode=mode)
    theirs = SyncVectorEnv([lambda: RustaerialEnv(short)], autoreset_mode=mode)
    same(ours.reset(seed=3), theirs.reset(seed=3))
    ours.action_space.seed(0)
    reasons = set()
    for _ in range(300):
        actions = ours.action_space.sample()
        mine, other = ours.step(actions), theirs.step(actions)
        same(mine, other)
        over = mine[2] | mine[3]
        if over.any():
            infos = mine[4]["final_info"] if mode is AutoresetMode.SAME_STEP else mine[4]
            reasons.add(infos["reason"][0])
            if mode is AutoresetMode.DISABLED:
                options = {"reset_mask": over}
                same(ours.reset(options=dict(options)), theirs.reset(options=dict(options)))
    assert reasons == {"too_far", "time_limit"}


def test_a_vector_environment_shares_memory_only_if_asked(short: dict[str, Any]) -> None:
    for copy in (True, False):
        envs = RustaerialVectorEnv(short, 4, copy=copy)
        first, _ = envs.reset(seed=0)
        shares = np.shares_memory(first, envs.batch.observations)
        assert shares != copy
        kept = first.copy()
        later, rewards, *_ = envs.step(envs.action_space.sample())
        assert np.array_equal(first, kept) == copy
        assert np.shares_memory(rewards, envs.batch.rewards) != copy


def test_seeds_for_each_environment(short: dict[str, Any]) -> None:
    envs = RustaerialVectorEnv(short, 3)
    a, _ = envs.reset(seed=[1, 2, 3])
    b, _ = envs.reset(seed=[1, 5, 3])
    assert [np.array_equal(x, y) for x, y in zip(a, b, strict=True)] == [True, False, True]
    with pytest.raises(ValueError, match="2 seeds for 3"):
        envs.reset(seed=[1, 2])


def test_the_two_vehicles_are_two_agents(pair: dict[str, Any]) -> None:
    env = RustaerialParallelEnv(pair)
    assert env.possible_agents == ["left_chassis", "right_chassis"]
    parallel_api_test(env, num_cycles=300)
    parallel_seed_test(lambda: RustaerialParallelEnv(pair), num_cycles=300)
    # One falls out of reach and ends the episode of both, and is the one that is blamed.
    pair["time_limit"] = 10
    env = RustaerialParallelEnv(pair)
    env.reset(seed=0)
    actions = {
        "left_chassis": np.full(4, -1, np.float32),
        "right_chassis": np.full(4, -0.264, np.float32),
    }
    while env.agents:
        _, rewards, ended, timed_out, infos = env.step(actions)
    assert ended == {"left_chassis": True, "right_chassis": True}
    assert not any(timed_out.values())
    assert infos["left_chassis"]["caught"] == ["too_far"]
    assert infos["right_chassis"]["caught"] == []
    assert env.step({}) == ({}, {}, {}, {}, {})
    env.reset()
    with pytest.raises(ValueError, match="no action for right_chassis"):
        env.step({"left_chassis": np.zeros(4)})
    with pytest.raises(ValueError, match=r"2 agents.*rustaerial\.pettingzoo"):
        RustaerialEnv(pair)
