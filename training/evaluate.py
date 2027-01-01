"""Flies a trained policy in 1,000 episodes that training has not seen. Needs only NumPy.

    python training/evaluate.py hover-1
    python training/evaluate.py --check training/results/*/*

`hover-1` is a folder that `train.py` has written. The result does not depend on the number of
threads, and the same policy always flies the same episodes. `--check` compares it with the
`evaluation.json` in each folder, and with `fresh.json` if there is one: other episodes, which
nobody had looked at when the settings were chosen. `--precise` flies in a more exact simulation than the one that
the policy knows, to see whether it lives from the errors of that one.
"""

from __future__ import annotations

import argparse
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

import rustaerial


EPISODES = 1000
"""With which a policy is tested, if the settings of its training have no `episodes`."""


@dataclass(frozen=True)
class Policy:
    """A small network with `tanh` between its layers."""

    mean: NDArray[np.float32]
    """Of each number of an observation in training. It is taken away, and the rest divided
    by `deviation` and cut to `limit`."""
    deviation: NDArray[np.float32]
    limit: np.float32
    weights: list[NDArray[np.float32]]
    offsets: list[NDArray[np.float32]]

    def __call__(self, observations: NDArray[Any]) -> NDArray[Any]:
        values: NDArray[Any] = (observations - self.mean) / self.deviation
        values = np.clip(values, -self.limit, self.limit)
        for weight, offset in zip(self.weights[:-1], self.offsets[:-1], strict=True):
            values = np.tanh(values @ weight.T + offset)
        # The environment cuts actions to their range.
        return np.asarray(values @ self.weights[-1].T + self.offsets[-1])

    def save(self, path: Path) -> None:
        layers = {f"weight{i}": weight for i, weight in enumerate(self.weights)}
        layers |= {f"offset{i}": offset for i, offset in enumerate(self.offsets)}
        numbers: dict[str, Any] = {"mean": self.mean, "deviation": self.deviation, **layers}
        np.savez(path, limit=self.limit, **numbers)

    @staticmethod
    def load(path: Path) -> Policy:
        # Plain numbers only: a file from somebody else cannot run code.
        with np.load(path, allow_pickle=False) as file:
            count = sum(name.startswith("weight") for name in file.files)
            return Policy(
                mean=file["mean"],
                deviation=file["deviation"],
                limit=np.float32(file["limit"]),
                weights=[file[f"weight{i}"] for i in range(count)],
                offsets=[file[f"offset{i}"] for i in range(count)],
            )


class Success:
    """Whether each episode did what the settings ask for. It must last to its time limit, so a
    crash is never a success. Besides, there are three kinds:

    - `observation`, `at_most` and `after`: from `after` seconds on, the length of this vector
      is never above `at_most`.
    - `reward`, `at_least` and `after`: from `after` seconds on, every single action earns at
      least so much of this term, without its weight.
    - `reward` and `at_least`: the sum of this term, without its weight, is at least so much.

    With several vehicles, each of them has to do it.
    """

    def __init__(self, batch: rustaerial.Batch, wanted: dict[str, Any]) -> None:
        self.batch, self.wanted = batch, wanted
        self.is_good = np.ones((batch.envs, len(batch.agents)), np.bool_)
        if "observation" in wanted:
            name = wanted["observation"]
            fields = [field.name for field in batch.observation_fields]
            self.columns = [fields.index(f"{name}/{axis}") for axis in "xyz"]
            self.scale = batch.observation_fields[self.columns[0]].scale
        else:
            self.column = batch.reward_names.index(wanted["reward"])
            self.weight = batch.task["reward"][self.column]["weight"]

    def look(self, flying: NDArray[np.bool_]) -> None:
        """After each step. `flying` says which episodes were not over before it."""
        batch, wanted = self.batch, self.wanted
        self.is_good &= ~(flying & batch.ended)[:, None]
        if "after" not in wanted:
            return
        if "observation" in wanted:
            seen = np.where(
                batch.ended[:, None, None], batch.final_observations, batch.observations
            )
            length = np.linalg.norm(seen[:, :, self.columns], axis=2) / self.scale
            holds = length <= wanted["at_most"]
        else:
            holds = batch.term_rewards[:, :, self.column] / self.weight >= wanted["at_least"] - 1e-3
        counts = flying & (batch.actions_made * batch.action_time >= wanted["after"])
        self.is_good &= holds | ~counts[:, None]

    def result(self) -> NDArray[np.bool_]:
        if "after" in self.wanted:
            return self.is_good.all(axis=1)
        done = self.batch.final_term_returns[:, :, self.column] / self.weight
        # A sum of 32-bit numbers.
        return np.asarray((self.is_good & (done >= self.wanted["at_least"] - 1e-3)).all(axis=1))


def evaluate(
    policy: Policy,
    task: rustaerial.TaskLike,
    success: dict[str, Any],
    *,
    episodes: int = EPISODES,
    seed: int = 1_000_000,
    precise: bool = False,
) -> dict[str, Any]:
    """One episode in each of `episodes` environments, without noise in the actions. One policy
    flies all vehicles of an environment, and returns are those of a vehicle."""
    batch = rustaerial.Batch(
        more_exact(task) if precise else task,
        episodes,
        seed=seed,
        autoreset="disabled",
        dtype="float64" if precise else "float32",
    )
    judge = Success(batch, success)
    flying = np.ones(episodes, np.bool_)
    while flying.any():
        batch.step(policy(batch.observations))
        judge.look(flying)
        flying &= ~(batch.ended | batch.timed_out)
    reasons = np.bincount(batch.reasons, minlength=len(batch.reason_names))
    terms = batch.final_term_returns.mean(axis=(0, 1))
    return {
        "episodes": episodes,
        "seed": seed,
        "success": float(judge.result().mean()),
        "return": float(batch.final_returns.mean()),
        "return_deviation": float(batch.final_returns.std()),
        "seconds": float(batch.final_lengths.mean() * batch.action_time),
        "rewards": dict(zip(batch.reward_names, map(float, terms), strict=True)),
        "reasons": {
            name: int(count)
            for name, count in zip(batch.reason_names, reasons, strict=True)
            if count
        },
    }


def more_exact(task: rustaerial.TaskLike) -> dict[str, Any]:
    """The same task with Runge-Kutta 4 and four times as many steps, each a quarter as long."""
    full = dict(rustaerial.Batch(task, 1).task)
    full["integrator"] = "rk4"
    full["timestep"] /= 4
    full["steps_per_action"] *= 4
    return full


def differs(
    found: dict[str, Any], published: dict[str, Any], *, other_processor: bool = False
) -> bool:
    """Whether the numbers are not those of the published policy.

    Another processor rounds differently. In a race this grows until the flight is another one:
    commands changed by one part in ten million end about 40 of 1,000 races differently. So there
    the episodes count as new ones, and the limit is what chance does to two sets of them, for
    which three standard deviations are allowed.
    """
    success, total = (abs(found[name] - published[name]) for name in ("success", "return"))
    if not other_processor:
        return bool(success > 0.01 or total > 0.01 * abs(published["return"]))
    rate = (found["success"] + published["success"]) / 2
    two_sets = (2 / published["episodes"]) ** 0.5
    return bool(
        success > 3 * (rate * (1 - rate)) ** 0.5 * two_sets
        or total > 3 * published["return_deviation"] * two_sets
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("folders", type=Path, nargs="+", help="what train.py has written")
    parser.add_argument("--episodes", type=int, help="instead of those of the settings")
    parser.add_argument("--seed", type=int, default=1_000_000)
    parser.add_argument("--precise", action="store_true", help="fly in a more exact simulation")
    parser.add_argument("--check", action="store_true", help="compare with evaluation.json")
    parser.add_argument(
        "--other-processor",
        action="store_true",
        help="with --check: this is another kind of processor than the published numbers are from",
    )
    given = parser.parse_args()
    wrong = []
    for folder in given.folders:
        settings = json.loads((folder / "settings.json").read_text("utf-8"))["training"]
        policy = Policy.load(folder / "policy.npz")
        judge = {
            "episodes": given.episodes or settings.get("episodes", EPISODES),
            "seed": given.seed,
            "precise": given.precise,
        }
        if not given.check:
            found = evaluate(policy, settings["task"], settings["success"], **judge)
            print(json.dumps(found, indent=2))
            continue
        files = [folder / "evaluation.json", folder / "fresh.json"]
        for file in files[: 1 + files[1].exists()]:
            published = json.loads(file.read_text("utf-8"))
            judge = {name: published[name] for name in ("episodes", "seed")}
            found = evaluate(policy, settings["task"], settings["success"], **judge)
            is_wrong = differs(found, published, other_processor=given.other_processor)
            shown = [
                f"{100 * numbers['success']:.1f} % succeed, return {numbers['return']:.2f}"
                for numbers in (found, published)
            ]
            print(f"{file}: {shown[0]}; published: {shown[1]}{' DIFFERENT' if is_wrong else ''}")
            if is_wrong:
                wrong.append(str(file))
    if wrong:
        raise SystemExit(f"not as published: {', '.join(wrong)}")


if __name__ == "__main__":
    main()
