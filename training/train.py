"""Trains a policy for a task with the PPO of Stable-Baselines3.

    python training/train.py training/hover.toml --seed 1 --out hover-1

`docs/learning.md` says how to set up Python for it. The settings file has the task, everything
that PPO is told, and what counts as a success. Into the folder `--out` go:

- `policy.npz`: the policy as plain numbers, which `evaluate.py` flies with NumPy alone
- `settings.json`: the complete task and training, with the versions of the programs
- `curve.csv`: how the training went
- `evaluation.json`: how the policy flies in 1,000 other episodes, or in `episodes` of them

With `--watch`, `rustaerial tui --training` shows the training while it runs.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import platform
import sys
import time
import tomllib
from collections.abc import Sequence
from importlib.metadata import version
from pathlib import Path
from typing import Any

import numpy as np
import torch
from evaluate import EPISODES, Policy, evaluate
from numpy.typing import NDArray
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.logger import configure
from stable_baselines3.common.running_mean_std import RunningMeanStd
from stable_baselines3.common.vec_env import VecEnv, VecNormalize

import rustaerial
from rustaerial.gymnasium import spaces


class Environments(VecEnv):
    """A `rustaerial.Batch` in the form that Stable-Baselines3 asks for. It knows no environments
    with several vehicles, so there each vehicle counts as one: all of them learn the same policy,
    each from its own observations and rewards."""

    def __init__(
        self,
        settings: dict[str, Any],
        seed: int,
        threads: int | None,
        broadcast: rustaerial.Broadcast | None = None,
    ) -> None:
        self.settings, self.seed_of_all, self.threads = settings, seed, threads
        self.broadcast = broadcast
        self.fly(taught(settings, stage(settings, 0)))
        self.render_mode = None
        super().__init__(settings["envs"] * self.agents, *spaces(self.batch))
        self.begin = time.perf_counter()

    def fly(self, task: rustaerial.TaskLike) -> None:
        """Takes this task from now on. It needs a `reset`."""
        self.batch = rustaerial.Batch(
            task, self.settings["envs"], seed=self.seed_of_all, threads=self.threads
        )
        self.agents = len(self.batch.agents)
        if self.broadcast:
            self.broadcast.show(self.batch)

    def reset(self) -> NDArray[Any]:
        self.batch.reset()
        return self.seen()

    def seen(self) -> NDArray[Any]:
        """What each vehicle sees now. PPO keeps it while the next step overwrites the array."""
        return self.batch.observations.reshape(self.num_envs, -1).copy()

    def step_async(self, actions: NDArray[Any]) -> None:
        self.batch.actions[:] = actions.reshape(self.batch.actions.shape)

    def step_wait(self) -> tuple[NDArray[Any], NDArray[Any], NDArray[np.bool_], list[Any]]:
        batch = self.batch
        batch.step()
        # An episode is over for all vehicles of an environment at once.
        over = np.repeat(batch.ended | batch.timed_out, self.agents)
        infos: list[dict[str, Any]] = [{} for _ in range(self.num_envs)]
        for number in np.flatnonzero(over):
            env, agent = divmod(number, self.agents)
            infos[number] = {
                "terminal_observation": batch.final_observations[env, agent].copy(),
                # PPO then estimates what would have come after the time limit.
                "TimeLimit.truncated": bool(batch.timed_out[env]),
                "episode": {
                    "r": float(batch.final_returns[env, agent]),
                    "l": int(batch.final_lengths[env]),
                    "t": time.perf_counter() - self.begin,
                },
            }
        return self.seen(), batch.rewards.reshape(-1).copy(), over, infos

    def close(self) -> None:
        pass

    def get_attr(self, attr_name: str, indices: Any = None) -> list[Any]:
        return [getattr(self, attr_name)] * len(list(self._get_indices(indices)))

    def set_attr(self, attr_name: str, value: Any, indices: Any = None) -> None:
        raise NotImplementedError("the environments of a batch cannot differ")

    def env_method(self, method_name: str, *args: Any, indices: Any = None, **more: Any) -> Any:
        raise NotImplementedError("the environments of a batch have no methods of their own")

    def env_is_wrapped(self, wrapper_class: Any, indices: Any = None) -> list[bool]:
        return [False] * len(list(self._get_indices(indices)))


def policy_of(model: PPO, normal: VecNormalize) -> Policy:
    """The policy that flies: without noise, and without what only training needs."""
    parts = [*model.policy.mlp_extractor.policy_net, model.policy.action_net]
    layers = [part for part in parts if isinstance(part, torch.nn.Linear)]
    seen = normal.obs_rms
    assert isinstance(seen, RunningMeanStd)
    return Policy(
        mean=seen.mean.astype(np.float32),
        # The same small number and limit as in `VecNormalize`.
        deviation=np.sqrt(seen.var + normal.epsilon).astype(np.float32),
        limit=np.float32(normal.clip_obs),
        weights=[layer.weight.detach().numpy().copy() for layer in layers],
        offsets=[layer.bias.detach().numpy().copy() for layer in layers],
    )


class Progress(BaseCallback):
    """Tests the policy now and then without noise, for the curve.

    `most_log_std = [first, last]` in the settings also limits the noise of the actions, by a
    limit that falls evenly. PPO lowers its noise by itself, but slowly. A policy that flies at
    the edge learns to count on the noise, and then crashes without it.
    """

    def __init__(self, settings: dict[str, Any], normal: VecNormalize, every: int) -> None:
        super().__init__()
        self.settings, self.normal, self.every = settings, normal, every
        self.next = 0
        self.lesson = stage(settings, 0)

    def _on_step(self) -> bool:
        return True

    def _on_rollout_start(self) -> None:
        assert isinstance(self.model, PPO)
        left = self.model._current_progress_remaining
        lesson = stage(self.settings, 1 - left)
        if lesson != self.lesson:
            self.lesson = lesson
            environments = self.normal.venv
            assert isinstance(environments, Environments)
            environments.fly(taught(self.settings, lesson))
            # All episodes begin again, so PPO must not go on with the old ones.
            self.model._last_obs = self.normal.reset()
            self.model._last_episode_starts = np.ones(self.normal.num_envs, np.bool_)
        if "most_log_std" in self.settings:
            first, last = self.settings["most_log_std"]
            with torch.no_grad():
                self.model.policy.log_std.clamp_(max=last + (first - last) * left)
        if self.num_timesteps < self.next:
            return
        self.next += self.every
        found = evaluate(
            policy_of(self.model, self.normal), self.settings["task"], self.settings["success"],
            episodes=episodes_of(self.settings) // 5, seed=TEST_SEED + 1,
        )  # fmt: skip
        for name in ("success", "return", "seconds"):
            self.logger.record(f"test/{name}", found[name])
        print(
            f"{self.num_timesteps:>10} steps: {100 * found['success']:5.1f} % succeed, "
            f"mean return {found['return']:.1f}",
            flush=True,
        )


def load() -> float | None:
    """How many programs wanted a core in the last minute. Windows does not say."""
    return round(os.getloadavg()[0], 1) if hasattr(os, "getloadavg") else None


def shorten(progress: Path, curve: Path) -> None:
    """Four digits are enough for a curve, and the files are kept in the repository."""
    with progress.open(newline="") as source, curve.open("w", newline="") as target:
        rows = csv.reader(source)
        writer = csv.writer(target, lineterminator="\n")
        names = next(rows)
        writer.writerow(names)
        whole = [name.endswith(("total_timesteps", "iterations", "n_updates")) for name in names]
        for row in rows:
            pairs = zip(row, whole, strict=True)
            writer.writerow(
                [value if keep or not value else f"{float(value):.4g}" for value, keep in pairs]
            )
    progress.unlink()


TEST_SEED = 1_000_000
"""Of the episodes that test a policy. Training uses small seeds, so it never sees them."""


def episodes_of(settings: dict[str, Any]) -> int:
    """How many episodes test the policy at the end."""
    return int(settings.get("episodes", EPISODES))


def stage(settings: dict[str, Any], done: float) -> dict[str, Any] | None:
    """The `[[lesson]]` of the settings for this part of the training, of which `done` is over.
    Each lasts until its own `until`, or to the end."""
    lessons = settings.get("lesson", [])
    return next((lesson for lesson in lessons if done < lesson.get("until", 1)), None)


def taught(settings: dict[str, Any], lesson: dict[str, Any] | None) -> dict[str, Any]:
    """The task that trains: the real one, with the changes of the lesson. Every test flies the
    real one. Of the terms in `random`, only the given settings change."""
    task = rustaerial.load_task(settings["task"])
    changes = {name: value for name, value in (lesson or {}).items() if name != "until"}
    for change in changes.pop("random", []):
        [found] = [term for term in task["random"] if term["term"] == change["term"]]
        found |= change
    return task | changes


def schedule(settings: dict[str, Any]) -> dict[str, Any]:
    """`learning_rate = [first, last]` falls evenly during the training."""
    rate = settings.get("learning_rate")
    if not isinstance(rate, list):
        return settings
    first, last = rate
    return {**settings, "learning_rate": lambda left: last + (first - last) * left}


def train(
    settings: dict[str, Any],
    seed: int,
    out: Path,
    steps: int,
    threads: int | None = None,
    broadcast: rustaerial.Broadcast | None = None,
) -> Policy:
    """Trains, and writes everything into the folder `out`."""
    out.mkdir(parents=True, exist_ok=True)
    if threads:
        torch.set_num_threads(threads)
    environments = Environments(settings, seed, threads, broadcast)
    normal = VecNormalize(environments, gamma=settings["ppo"].get("gamma", 0.99))
    model = PPO(
        "MlpPolicy",
        normal,
        seed=seed,
        device="cpu",
        policy_kwargs=dict(settings.get("policy", {})),
        **schedule(settings["ppo"]),
    )
    task = rustaerial.Batch(settings["task"], 1).task
    # Without the place of the file on this machine.
    task["model"] = Path(task["model"]).name
    about: dict[str, Any] = {
        "seed": seed,
        "steps": steps,
        "training": settings,
        "full_task": task,
        "versions": {
            name: version(name)
            for name in ("rustaerial", "stable-baselines3", "torch", "numpy", "gymnasium")
        },
        "machine": f"{platform.system()} {platform.machine()}, {torch.get_num_threads()} threads",
    }
    model.set_logger(configure(str(out), ["csv"]))
    updates = steps // (environments.num_envs * model.n_steps)
    begin, before = time.perf_counter(), load()
    # About 60 rows for the curve.
    model.learn(
        steps,
        callback=Progress(settings, normal, max(steps // 20, 1)),
        log_interval=max(updates // 60, 1),
    )
    about["seconds"] = round(time.perf_counter() - begin)
    about["load_average"] = [before, load()]
    model.logger.close()
    shorten(out / "progress.csv", out / "curve.csv")
    (out / "settings.json").write_text(json.dumps(about, indent=2) + "\n", "utf-8")
    policy = policy_of(model, normal)
    policy.save(out / "policy.npz")
    return policy


def main(arguments: Sequence[str]) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("settings", type=Path, help="such as training/hover.toml")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--out", type=Path, required=True, help="a folder for the results")
    parser.add_argument("--steps", type=int, help="instead of those of the settings")
    parser.add_argument(
        "--threads", type=int, help="fewer than there are cores help if other programs run"
    )
    parser.add_argument(
        "--watch", action="store_true", help="let `rustaerial tui --training` show the training"
    )
    given = parser.parse_args(arguments)
    settings = tomllib.loads(given.settings.read_text("utf-8"))
    begin = time.perf_counter()
    steps = given.steps or settings["steps"]
    broadcast = None
    if given.watch:
        broadcast = rustaerial.Broadcast(f"{given.settings.stem}, seed {given.seed}")
        print("To watch, run in another terminal: rustaerial tui --training", flush=True)
    policy = train(settings, given.seed, given.out, steps, given.threads, broadcast)
    if broadcast:
        broadcast.close()
    print(f"trained for {time.perf_counter() - begin:.0f} s")
    found = evaluate(
        policy, settings["task"], settings["success"],
        episodes=episodes_of(settings), seed=TEST_SEED,
    )  # fmt: skip
    (given.out / "evaluation.json").write_text(json.dumps(found, indent=2) + "\n", "utf-8")
    print(json.dumps(found, indent=2))


if __name__ == "__main__":
    main(sys.argv[1:])
