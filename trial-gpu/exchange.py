"""What it costs to pass observations and actions between the simulator on the GPU and PyTorch.

    python exchange.py --out results/this.json

`measure.py` runs this after everything else, and installs what it needs. Alone it needs cargo,
NumPy, PyTorch and the package `rustaerial` of this repository; docs/learning.md says how to build
that.

Three ways to fly the task `hover` without contact are compared. Each ends with
the same tensors of a rollout, on the device where PyTorch learns:

- `exchange`: the GPU simulates, PyTorch chooses every action. Everything passes through the
  memory of the processor, which works on every platform.
- `rollout`: the GPU simulates, and the same network in a shader chooses the actions. The weights
  go there once, and everything comes back once for each rollout.
- `cpu`: `rustaerial.Batch` simulates on all cores, PyTorch chooses every action.

With `--device cuda` or `mps` PyTorch calculates there; the default is `cuda` if there is one.
"""

from __future__ import annotations

import argparse
import ctypes
import json
import math
import os
import platform
import statistics
import subprocess
import time
from pathlib import Path
from typing import Any

import numpy as np
import torch
from torch.utils.dlpack import from_dlpack

import rustaerial

HERE = Path(__file__).resolve().parent
POLICY = HERE.parent / "training/results/hover/1/policy.npz"
SEEN, DONE, STEPS = 18, 4, 5
RUNNING, ENDED, TIMED_OUT, NOT_FINITE = range(4)
PARTS = ("give", "wait", "take", "act", "steps", "observe")


def build() -> ctypes.CDLL:
    """The simulator as a library that Python can call."""
    command = ["cargo", "rustc", "--release", "--lib", "--crate-type", "cdylib"]
    subprocess.run(command, cwd=HERE, check=True)
    folder = Path(os.environ.get("CARGO_TARGET_DIR", HERE / "target")) / "release"
    name = {"Darwin": "libtrial_gpu.dylib", "Windows": "trial_gpu.dll"}
    library = ctypes.CDLL(str(folder / name.get(platform.system(), "libtrial_gpu.so")))
    pointer, size = ctypes.c_void_p, ctypes.c_size_t
    for function, result, arguments in [
        ("trial_gpu", pointer, [ctypes.c_char_p, ctypes.c_char_p]),
        ("trial_describe", ctypes.c_char_p, [pointer]),
        ("trial_open", pointer,
         [pointer, size, size, ctypes.c_uint32, size, ctypes.c_uint64, ctypes.c_float]),
        ("trial_close", None, [pointer]),
        ("trial_begin", ctypes.c_bool, [pointer, pointer]),
        ("trial_exchange", ctypes.c_bool, [pointer] * 4),
        ("trial_rollout", ctypes.c_bool, [pointer] * 4),
    ]:  # fmt: skip
        getattr(library, function).restype = result
        getattr(library, function).argtypes = arguments
    return library


class Policy:
    """The published policy of `hover`, with noise as in training."""

    def __init__(self, device: str, log_deviation: float = -1.0) -> None:
        with np.load(POLICY, allow_pickle=False) as file:
            numbers = {name: file[name] for name in file.files}
        self.numpy, self.limit = numbers, float(numbers["limit"])
        self.log_deviation = log_deviation
        self.hidden = len(numbers["offset0"])
        self.at = {name: torch.from_numpy(value).to(device) for name, value in numbers.items()}

    def mean(self, seen: torch.Tensor) -> torch.Tensor:
        at = self.at
        values = ((seen - at["mean"]) / at["deviation"]).clamp(-self.limit, self.limit)
        for layer in range(2):
            values = torch.tanh(
                torch.nn.functional.linear(values, at[f"weight{layer}"], at[f"offset{layer}"])
            )
        return torch.nn.functional.linear(values, at["weight2"], at["offset2"])

    def chance(self, noise: torch.Tensor) -> torch.Tensor:
        """The logarithm of the density of an action that is so many deviations off its mean."""
        constant = self.log_deviation + 0.5 * math.log(2 * math.pi)
        return (-0.5 * noise * noise - constant).sum(-1)

    def __call__(self, seen: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
        mean = self.mean(seen)
        noise = torch.randn_like(mean)
        return mean + math.exp(self.log_deviation) * noise, self.chance(noise)

    def for_shader(self) -> torch.Tensor:
        """See `weights` in exchange.wgsl: observations filled up to a multiple of four, and
        weights in pieces of four outputs by four inputs."""
        file = self.numpy

        def padded(rows: np.ndarray, fill: float = 0.0) -> np.ndarray:
            missing = -rows.shape[-1] % 4
            wide = [(0, 0)] * (rows.ndim - 1) + [(0, missing)]
            return np.pad(rows, wide, constant_values=fill).ravel()

        parts = [padded(file["mean"]), padded(file["deviation"], 1.0)]
        for layer in range(3):
            weight = file[f"weight{layer}"]
            pieces = padded(weight).reshape(len(weight) // 4, 4, -1, 4).swapaxes(1, 2)
            parts += [pieces.ravel(), file[f"offset{layer}"]]
        parts.append(np.full(DONE, self.log_deviation))
        return torch.from_numpy(np.concatenate(parts).astype(np.float32))


def record(copies: int, decisions: int, device: str = "cpu") -> dict[str, torch.Tensor]:
    """What learning needs from a rollout. An episode ends by time at most once in it."""
    shapes = {
        "seen": (decisions + 1, copies, SEEN),
        "rewards": (decisions, copies),
        "reasons": (decisions, copies),
        "final_seen": (copies, SEEN),
        "actions": (decisions, copies, DONE),
        "chances": (decisions, copies),
    }
    return {name: torch.zeros(shape, device=device) for name, shape in shapes.items()}


class Simulator:
    """`Environments` of exchange.rs."""

    def __init__(self, library: ctypes.CDLL, gpu: int, copies: int, decisions: int,
                 policy: Policy, seed: int = 1) -> None:  # fmt: skip
        self.library, self.copies = library, copies
        self.handle = library.trial_open(
            gpu, copies, decisions, STEPS, policy.hidden, seed, policy.limit
        )
        if not self.handle:
            raise RuntimeError("the environments cannot be made; the reason is above")
        self.parts = (ctypes.c_double * len(PARTS))()

    def begin(self) -> torch.Tensor:
        seen = torch.zeros(self.copies, SEEN)
        if not self.library.trial_begin(self.handle, seen.data_ptr()):
            raise RuntimeError("the GPU failed; the reason is above")
        return seen

    def call(self, function: str, given: torch.Tensor, out: list[torch.Tensor]) -> dict[str, float]:
        """`given` and `out` are on the CPU and contiguous, so Rust copies straight into them."""
        assert given.is_contiguous() and all(array.is_contiguous() for array in out)
        places = (ctypes.c_void_p * len(out))(*(array.data_ptr() for array in out))
        done = getattr(self.library, function)(self.handle, given.data_ptr(), places, self.parts)
        if not done:
            raise RuntimeError("the GPU failed; the reason is above")
        return dict(zip(PARTS, self.parts, strict=True))

    def exchange(self, actions: torch.Tensor, out: list[torch.Tensor]) -> dict[str, float]:
        return self.call("trial_exchange", actions, out)

    def rollout(self, weights: torch.Tensor, out: dict[str, torch.Tensor]) -> dict[str, float]:
        return self.call("trial_rollout", weights, list(out.values()))

    def close(self) -> None:
        self.library.trial_close(self.handle)


def task() -> dict[str, Any]:
    """`hover` without contact, which the shader does not have."""
    hover = rustaerial.load_task("hover")
    hover["contact"] = "off"
    hover["end"] = [end for end in hover["end"] if end["term"] != "touching"]
    return hover


def most(a: torch.Tensor, b: torch.Tensor) -> float:
    return float((a - b).abs().max())


class Difference:
    """How far the environments of others are from `rustaerial.Batch` in 32 bit."""

    def __init__(self, copies: int) -> None:
        self.same = torch.ones(copies, dtype=torch.bool)
        self.other_ends = 0
        self.after_1_s = math.nan
        self.seen: list[float] = []
        self.rewards: list[float] = []

    def add(self, cpu: rustaerial.Batch, seen: torch.Tensor, rewards: torch.Tensor,
            ended: torch.Tensor, timed_out: torch.Tensor) -> None:  # fmt: skip
        agrees = torch.from_numpy(cpu.ended.copy()) == ended
        agrees &= torch.from_numpy(cpu.timed_out.copy()) == timed_out
        self.other_ends += int((self.same & ~agrees).sum())
        # An end in another step makes the rest of the copy another flight.
        self.same &= agrees
        theirs = torch.from_numpy(cpu.observations.copy())[:, 0]
        self.seen.append(most(seen[self.same], theirs[self.same]))
        self.rewards.append(
            most(rewards[self.same], torch.from_numpy(cpu.rewards.copy())[self.same, 0])
        )
        if len(self.seen) == 100:
            first = self.same & torch.from_numpy(cpu.episodes == 0)
            self.after_1_s = float((seen - theirs)[first, :3].norm(dim=-1).max())

    def json(self) -> dict[str, float]:
        return {
            "position_after_1_s_in_m": self.after_1_s,
            "largest_of_observations": max(self.seen),
            "largest_of_rewards": max(self.rewards),
            "copies_with_an_end_in_another_step": self.other_ends,
        }


def check(library: ctypes.CDLL, gpu: int) -> dict[str, Any]:
    """Compares the environments with `rustaerial.Batch`, and the network with PyTorch."""
    copies, seed = 1024, 1_000_000
    found: dict[str, Any] = {"copies": copies}
    quiet, noisy = Policy("cpu", -30.0), Policy("cpu")

    # The same actions for all, through many episodes. Nothing corrects a difference, so it grows
    # until an episode is over. What 64 bit changes on the processor shows how much is rounding.
    wild = Policy("cpu", 0.0)
    torch.manual_seed(1)
    cpu = rustaerial.Batch(task(), copies, seed=seed)
    double = rustaerial.Batch(task(), copies, seed=seed, dtype="float64")
    ours = Simulator(library, gpu, copies, 1, quiet, seed)
    seen, theirs = ours.begin(), torch.from_numpy(cpu.observations.copy())[:, 0]
    found["first_observation"] = most(seen, theirs)
    rewards, reasons, final = torch.zeros(copies), torch.zeros(copies), torch.zeros(copies, SEEN)
    of_gpu, of_double = Difference(copies), Difference(copies)
    ends = [0, 0]
    for _ in range(1100):
        # Half of the copies fly calmly to the end of the time, the others soon fly away.
        actions = quiet.mean(theirs)
        actions[::2] = wild(theirs[::2])[0]
        ours.exchange(actions, [seen, rewards, reasons, final])
        cpu.step(actions.numpy()[:, None])
        double.step(actions.numpy()[:, None])
        of_gpu.add(cpu, seen, rewards, reasons == ENDED, reasons == TIMED_OUT)
        numbers = [double.observations[:, 0], double.rewards[:, 0], double.ended, double.timed_out]
        of_double.add(cpu, *(torch.from_numpy(array.copy()) for array in numbers))
        theirs = torch.from_numpy(cpu.observations.copy())[:, 0]
        ends = [ends[0] + int(cpu.ended.sum()), ends[1] + int(cpu.timed_out.sum())]
    ours.close()
    found["same_actions"] = {
        "actions": 1100,
        "ended": ends[0],
        "timed_out": ends[1],
        "gpu_to_32_bit": of_gpu.json(),
        "64_bit_to_32_bit": of_double.json(),
    }

    # The network alone: on the observations that the shader saw, PyTorch must give its actions.
    ours = Simulator(library, gpu, copies, 32, quiet, seed)
    ours.begin()
    out = record(copies, 32)
    network = 0.0
    for _ in range(16):
        ours.rollout(quiet.for_shader(), out)
        network = max(network, most(quiet.mean(out["seen"][:-1]), out["actions"]))
    ours.close()
    exact = torch.cat([quiet.mean(row) for row in out["seen"][:-1]])
    precise = Policy("cpu")
    precise.at = {name: value.double() for name, value in precise.at.items()}
    rounding = most(precise.mean(out["seen"][:-1].double()).flatten(0, 1), exact.double())
    found["network"] = {"largest_difference": network, "of_32_to_64_bit_in_pytorch": rounding}

    # The noise: the density that the shader gives must be that of its action.
    ours = Simulator(library, gpu, copies, 32, noisy, seed)
    ours.begin()
    chances, noises = 0.0, []
    for _ in range(16):
        ours.rollout(noisy.for_shader(), out)
        noise = (out["actions"] - noisy.mean(out["seen"][:-1])) / math.exp(noisy.log_deviation)
        chances = max(chances, most(noisy.chance(noise), out["chances"]))
        noises.append(noise.flatten().double())
    ours.close()
    noise = torch.cat(noises)
    of_actions = noise.view(-1, DONE)
    found["noise"] = {
        "largest_difference_of_log_density": chances,
        "numbers": len(noise),
        "mean": float(noise.mean()),
        "variance": float(noise.var()),
        "fourth_moment": float((noise**4).mean()),
        "largest_correlation_of_actions": most(
            torch.corrcoef(of_actions.T), torch.eye(DONE, dtype=torch.float64)
        ),
    }

    # The policy flies whole episodes in the shader: the success of docs/learning.md.
    ours = Simulator(library, gpu, 1000, 500, quiet, seed)
    ours.begin()
    out = record(1000, 500)
    ours.rollout(quiet.for_shader(), out)
    ours.close()
    far = out["seen"][1:, :, :3].norm(dim=-1)
    # The last observation is already that of the next episode.
    far[-1] = out["final_seen"][:, :3].norm(dim=-1)
    good = (out["reasons"][-1] == TIMED_OUT) & (out["reasons"][:-1] == RUNNING).all(0)
    good &= (far[199:] <= 0.1).all(0)
    returns = {"shader": out["rewards"].sum(0)}
    cpu = rustaerial.Batch(task(), 1000, seed=seed)
    double = rustaerial.Batch(task(), 1000, seed=seed, dtype="float64")
    for name, batch, policy in (("32_bit", cpu, quiet), ("64_bit", double, precise)):
        for _ in range(500):
            batch.step(policy.mean(torch.from_numpy(batch.observations.copy())).numpy())
        returns[name] = torch.from_numpy(batch.final_returns.copy())[:, 0]
    found["episodes"] = {
        "success": float(good.float().mean()),
        "mean_returns": {name: float(value.mean()) for name, value in returns.items()},
        "largest_difference_to_32_bit": {
            name: most(returns[name], returns["32_bit"]) for name in ("shader", "64_bit")
        },
    }
    return found


def finish(device: str) -> None:
    """Waits for PyTorch's own GPU."""
    if device == "cuda":
        torch.cuda.synchronize()
    elif device == "mps":
        torch.mps.synchronize()


class Way:
    """One way to fill a rollout. `fly` returns seconds for each part of it."""

    def __init__(self, copies: int, decisions: int, policy: Policy, device: str) -> None:
        self.copies, self.decisions, self.policy, self.device = copies, decisions, policy, device
        self.out = record(copies, decisions, device)
        self.rounds: list[dict[str, float]] = []

    def fly(self) -> dict[str, float]:
        raise NotImplementedError

    def measure(self) -> None:
        begin = time.perf_counter()
        parts = self.fly()
        finish(self.device)
        parts["all"] = time.perf_counter() - begin
        self.rounds.append({name: value / self.decisions for name, value in parts.items()})

    def close(self) -> None:
        pass


class Exchange(Way):
    def __init__(self, library: ctypes.CDLL, gpu: int, copies: int, decisions: int,
                 policy: Policy, device: str) -> None:  # fmt: skip
        super().__init__(copies, decisions, policy, device)
        self.simulator = Simulator(library, gpu, copies, 1, policy)
        # PyTorch learns on the CPU: Rust writes right into the rollout. Otherwise it needs a
        # stop in memory that the card can fetch from by itself.
        pinned = device == "cuda"
        self.host = [
            torch.zeros(shape, pin_memory=pinned)
            for shape in ((copies, SEEN), copies, copies, (copies, SEEN))
        ]
        self.now = self.simulator.begin().to(device)

    def fly(self) -> dict[str, float]:
        out, clock = self.out, time.perf_counter
        parts = dict.fromkeys(("policy", "move", *PARTS), 0.0)
        out["seen"][0] = self.now
        for now in range(self.decisions):
            begin = clock()
            actions, out["chances"][now] = self.policy(out["seen"][now])
            out["actions"][now] = actions
            # With PyTorch on a GPU this waits until it has them.
            actions = actions.cpu()
            parts["policy"] += clock() - begin
            if self.device == "cpu":
                to = [out["seen"][now + 1], out["rewards"][now], out["reasons"][now]]
                to.append(out["final_seen"])
                times = self.simulator.exchange(actions, to)
            else:
                times = self.simulator.exchange(actions, self.host)
                begin = clock()
                out["seen"][now + 1].copy_(self.host[0])
                out["rewards"][now].copy_(self.host[1])
                out["reasons"][now].copy_(self.host[2])
                out["final_seen"].copy_(self.host[3])
                finish(self.device)
                parts["move"] += clock() - begin
            for name, value in times.items():
                parts[name] += value
        self.now = out["seen"][-1].clone()
        return parts

    def close(self) -> None:
        self.simulator.close()


class Rollout(Way):
    def __init__(self, library: ctypes.CDLL, gpu: int, copies: int, decisions: int,
                 policy: Policy, device: str) -> None:  # fmt: skip
        super().__init__(copies, decisions, policy, device)
        self.simulator = Simulator(library, gpu, copies, decisions, policy)
        self.simulator.begin()
        self.host = self.out
        if device != "cpu":
            self.host = record(copies, decisions)
            if device == "cuda":
                self.host = {name: value.pin_memory() for name, value in self.host.items()}

    def fly(self) -> dict[str, float]:
        begin = time.perf_counter()
        # As after an update: the weights are new each time.
        weights = self.policy.for_shader()
        parts = {"policy": time.perf_counter() - begin, "move": 0.0}
        parts |= self.simulator.rollout(weights, self.host)
        if self.device != "cpu":
            begin = time.perf_counter()
            for name, value in self.host.items():
                self.out[name].copy_(value)
            finish(self.device)
            parts["move"] = time.perf_counter() - begin
        return parts

    def close(self) -> None:
        self.simulator.close()


class Cpu(Way):
    def __init__(self, copies: int, decisions: int, policy: Policy, device: str) -> None:
        super().__init__(copies, decisions, policy, device)
        self.batch = rustaerial.Batch(task(), copies, seed=1)

    def fly(self) -> dict[str, float]:
        out, batch, clock = self.out, self.batch, time.perf_counter
        parts = dict.fromkeys(("policy", "steps", "move"), 0.0)
        # These share the memory of the simulator, so the only copies are those into the rollout.
        seen, rewards = from_dlpack(batch.observations), from_dlpack(batch.rewards)
        out["seen"][0] = seen[:, 0]
        for now in range(self.decisions):
            begin = clock()
            actions, out["chances"][now] = self.policy(out["seen"][now])
            out["actions"][now] = actions
            batch.actions[:, 0] = actions.cpu().numpy()
            middle = clock()
            batch.step()
            end = clock()
            out["seen"][now + 1] = seen[:, 0]
            out["rewards"][now] = rewards[:, 0]
            out["reasons"][now] = torch.from_numpy(batch.ended + 2.0 * batch.timed_out)
            # Few or none, except when many episodes began together.
            late = np.flatnonzero(batch.timed_out)
            if len(late):
                rows = torch.from_numpy(batch.final_observations[late, 0]).to(self.device)
                out["final_seen"][torch.from_numpy(late).to(self.device)] = rows
            finish(self.device)
            parts["policy"] += middle - begin
            parts["steps"] += end - middle
            parts["move"] += clock() - end
        return parts


def summary(way: Way) -> dict[str, Any]:
    """For each part the median and least of the rounds, in microseconds for an action of all."""
    names = way.rounds[0]
    times = {name: [1e6 * part[name] for part in way.rounds] for name in names}
    total = times["all"]
    return {
        "us": {
            name: {"median": round(statistics.median(values), 1), "least": round(min(values), 1)}
            for name, values in times.items()
        },
        "million_actions_per_s_median": round(way.copies / statistics.median(total), 3),
        "million_actions_per_s_most": round(way.copies / min(total), 3),
    }


def speed(library: ctypes.CDLL, gpu: int, sizes: list[int], rounds: int,
          device: str) -> dict[str, Any]:  # fmt: skip
    policy = Policy(device)
    rows = []
    before = os.getloadavg() if hasattr(os, "getloadavg") else None
    for copies in sizes:
        # A rollout has 32 actions, as for `hover`. 65,536 copies of them do not fit into the
        # 128 MiB that WebGPU allows by default for a buffer in a shader.
        most_decisions = 16 if copies > 32768 else 32
        single = 8 if copies >= 16384 else 16
        ways: dict[str, Way] = {
            "exchange": Exchange(library, gpu, copies, single, policy, device),
            "rollout": Rollout(library, gpu, copies, most_decisions, policy, device),
            "cpu": Cpu(copies, single, policy, device),
        }
        with torch.no_grad():
            # Until episodes are at different places. Then in turns, so that another program does
            # not disturb one way alone.
            for _ in range(rounds + 3):
                for way in ways.values():
                    way.measure()
        row: dict[str, Any] = {"copies": copies, "actions_of_a_rollout": most_decisions}
        for name, way in ways.items():
            way.rounds = way.rounds[3:]
            row[name] = summary(way)
            way.close()
        rows.append(row)
        show(row)
    return {
        "pytorch_device": device,
        "pytorch_threads": torch.get_num_threads(),
        "steps_per_action": STEPS,
        "rounds": rounds,
        "load_before": before,
        "load_after": os.getloadavg() if hasattr(os, "getloadavg") else None,
        "rows": rows,
    }


def show(row: dict[str, Any]) -> None:
    for name in ("exchange", "rollout", "cpu"):
        parts = row[name]["us"]
        shown = ", ".join(f"{part} {value['median']:.0f}" for part, value in parts.items())
        rate = row[name]["million_actions_per_s_median"]
        print(f"{row['copies']:>6} {name:<8} {rate:6.2f} M/s | us per action: {shown}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, help="a JSON file, to which this is added")
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    parser.add_argument("--copies", type=int, nargs="+", default=[256, 1024, 4096, 16384, 65536])
    parser.add_argument("--rounds", type=int, default=9)
    parser.add_argument("--only", choices=["check", "speed"])
    parser.add_argument("--backend", default="", help="metal, vulkan or dx12")
    parser.add_argument("--adapter", default="", help="a part of the name of the GPU")
    given = parser.parse_args()
    library = build()
    gpu = library.trial_gpu(given.backend.encode(), given.adapter.encode())
    if not gpu:
        raise SystemExit(1)
    result: dict[str, Any] = {
        "gpu": json.loads(library.trial_describe(gpu)),
        "versions": {
            "python": platform.python_version(),
            "torch": torch.__version__,
            "numpy": np.__version__,
            "system": platform.platform(),
            "cuda": torch.version.cuda,
            "cuda_device": torch.cuda.get_device_name() if torch.cuda.is_available() else None,
        },
    }

    def save() -> None:
        # What was measured stays if a later part fails.
        if given.out:
            old = json.loads(given.out.read_text("utf-8")) if given.out.exists() else {}
            given.out.write_text(json.dumps(old | {"exchange": result}, indent=2) + "\n", "utf-8")

    if given.only != "speed":
        with torch.no_grad():
            result["check"] = check(library, gpu)
        print(json.dumps(result["check"], indent=2), flush=True)
        save()
    if given.only != "check":
        result["speed"] = []
        for device in dict.fromkeys(("cpu", given.device)):
            print(f"PyTorch on {device}")
            result["speed"].append(speed(library, gpu, given.copies, given.rounds, device))
            save()


if __name__ == "__main__":
    main()
