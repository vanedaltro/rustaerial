"""How many steps learning environments make in a second, from Python.

    python crates/rustaerial-python/benches/environments.py

It measures the installed package, so install a wheel first. A step of an environment is one
action, with its observation and reward, and the next episode where one is over. The numbers
are in docs/benchmarks.md, which explains them.
"""

from __future__ import annotations

import argparse
import os
import statistics
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

import numpy as np

import rustaerial

TARGET = 0.05  # s
CONTACT_AND_SENSORS = {
    "neither": {"contact": "off", "sensors": False},
    "contact noticed": {"contact": "detect", "sensors": False},
    "contact": {"contact": "solve", "sensors": False},
    "sensors": {"contact": "off", "sensors": True},
    "contact and sensors": {"contact": "solve", "sensors": True},
}


@dataclass
class Line:
    """A line of a table. `call` makes one step with all environments."""

    name: str
    envs: int
    threads: int
    call: Callable[[], object]
    times: list[float] = field(default_factory=list)
    """In seconds, for one call."""

    def measure(self) -> None:
        """Repeats the call for about `TARGET` seconds."""
        calls = 0
        begin = time.perf_counter()
        while time.perf_counter() - begin < TARGET or calls < 2:
            self.call()
            calls += 1
        self.times.append((time.perf_counter() - begin) / calls)


def compare(lines: list[Line], rounds: int) -> None:
    """Measures all lines in turns, so that a disturbance does not hit one alone."""
    for line in lines:
        line.measure()
        line.times.clear()
    for _ in range(rounds):
        for line in lines:
            line.measure()


def table(lines: list[Line]) -> None:
    print("| Environments | Copies | Threads | Median | Middle half | Most |")
    print("|---|---|---|---|---|---|")
    for line in lines:
        rates = [line.envs / time for time in line.times]
        low, median, high = statistics.quantiles(rates, n=4, method="inclusive")
        cells = [line.name, line.envs, line.threads, thousands(median)]
        cells += [f"{thousands(low)} to {thousands(high)}", thousands(max(rates))]
        print(f"| {' | '.join(map(str, cells))} |")


def thousands(rate: float) -> str:
    return f"{rate / 1e3:,.0f}" if rate > 1e4 else f"{rate / 1e3:.1f}"


def ours(name: str, task: Any, envs: int, threads: int) -> Line:
    """Random actions around those that hover. Most episodes end with a crash or far away."""
    batch = rustaerial.Batch(task, envs, threads=threads, seed=1)
    random = np.random.default_rng(1)
    center = batch.actions.copy()
    if batch.task["action"]["term"] == "motor":
        center[:] = batch.task["action"]["start"]
    noise = [random.uniform(-0.3, 0.3, center.shape).astype(center.dtype) for _ in range(16)]
    actions = [center + part for part in noise]
    calls = 0

    def call() -> None:
        nonlocal calls
        batch.step(actions[calls % len(actions)])
        calls += 1

    # Until the episodes are at different places, as they are when a policy learns.
    for _ in range(300 if envs <= 4096 else 100):
        call()
    return Line(name, envs, threads, call)


def profile(rounds: int) -> None:
    """Splits the time of a step into the engine and the rest, on one thread.

    Actions of 5 and of 25 engine steps differ only in engine steps. What is left at none is
    the work for each action: reading and writing the state, observations, rewards, ends and
    new episodes.
    """
    print("\n| Task | Engine step ns | Rest of an action ns | Part of the engine at 5 steps |")
    print("|---|---|---|---|")
    for task in rustaerial.tasks():
        short, long = (
            ours(task, {**rustaerial.load_task(task), "steps_per_action": steps}, 256, 1)
            for steps in (5, 25)
        )
        compare([short, long], rounds)
        # The least times, which other programs hardly disturb.
        of_five, of_many = (min(line.times) / line.envs * 1e9 for line in (short, long))
        step = (of_many - of_five) / 20
        print(f"| {task} | {step:.0f} | {of_five - 5 * step:.0f} | {5 * step / of_five:.0%} |")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--rounds", type=int, default=15)
    parser.add_argument("--threads", type=int, default=os.cpu_count(), help="besides 1")
    given = parser.parse_args()
    print(f"rustaerial {rustaerial.__version__}, thousand steps of an environment in a second")
    hover = rustaerial.load_task("hover")
    sizes = [(1, 1), (64, 1), (1024, 1), (1024, given.threads)]
    sizes += [(4096, given.threads), (16384, given.threads)]
    print("\nHover:\n")
    lines = [
        ours(name, {**hover, **changes}, envs, threads)
        for name, changes in CONTACT_AND_SENSORS.items()
        for envs, threads in sizes
    ]
    compare(lines, given.rounds)
    table(lines)
    print("\nEach task as it comes:\n")
    lines = [
        ours(task, task, envs, threads)
        for task in rustaerial.tasks()
        for envs, threads in [(1024, 1), (4096, given.threads)]
    ]
    compare(lines, given.rounds)
    table(lines)
    profile(given.rounds)


if __name__ == "__main__":
    main()
