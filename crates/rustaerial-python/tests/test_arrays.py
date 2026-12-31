"""Arrays share the memory of the simulator, and nothing can break it."""

from __future__ import annotations

import gc
import os
import sys
import threading
import time
from typing import Any

import numpy as np
import pytest
import torch

import rustaerial
from rustaerial import Batch

ARRAYS = [name for name, kind in Batch.__annotations__.items() if "NDArray" in str(kind)]
WRITABLE = {"actions", "commands"}


def address(array: np.ndarray) -> int:
    return array.ctypes.data


def test_every_array_stays_in_its_place_and_changes_there(short: dict[str, Any]) -> None:
    batch = Batch(short, envs=20, autoreset="next_step")
    assert len(ARRAYS) == 18
    arrays = {name: getattr(batch, name) for name in ARRAYS}
    engine = {name: memory for name, _, _, memory in batch._engine.arrays()}
    before = {name: array.copy() for name, array in arrays.items()}
    saved = batch.save()
    for _ in range(40):
        batch.step(np.full(batch.actions.shape, 0.5))
    for name, array in arrays.items():
        # The engine gives the same place when it is asked again.
        assert address(array) == address(np.frombuffer(engine[name], np.uint8)), name
        assert getattr(batch, name) is array
    # Without a new look at the batch, the old arrays have the new numbers.
    for name in ("observations", "rewards", "final_returns", "episodes"):
        assert not np.array_equal(arrays[name], before[name]), name
    batch.restore(saved)
    assert np.array_equal(arrays["observations"], before["observations"])


@pytest.mark.filterwarnings("ignore:The given NumPy array is not writable")
@pytest.mark.parametrize("dtype", ["float32", "float64"])
def test_pytorch_uses_the_same_memory(dtype: Any) -> None:
    batch = Batch("hover", envs=16, dtype=dtype)
    assert batch.observations.dtype == dtype
    for name in ("observations", "rewards", "ended", "timed_out", "actions"):
        array = getattr(batch, name)
        tensor = torch.from_dlpack(array)
        assert tensor.data_ptr() == address(array), name
        assert tensor.shape == array.shape
    seen = torch.from_dlpack(batch.observations)
    old = seen.clone()
    # And back: what PyTorch writes is what the drones do.
    torch.from_dlpack(batch.actions).fill_(0.75)
    assert (batch.actions == 0.75).all()
    batch.step()
    assert not torch.equal(seen, old)
    assert np.array_equal(seen.numpy(), batch.observations)
    # `as_tensor`, as learning libraries call it, does not copy either.
    assert torch.as_tensor(batch.observations).data_ptr() == address(batch.observations)


def test_only_actions_and_commands_can_be_written() -> None:
    batch = Batch("hover", envs=2)
    for name in ARRAYS:
        array = getattr(batch, name)
        assert array.flags.writeable == (name in WRITABLE), name
        if name not in WRITABLE:
            with pytest.raises(ValueError, match="read-only"):
                array[...] = 1
            with pytest.raises(ValueError, match="WRITEABLE"):
                array.flags.writeable = True
    memory = {name: memory for name, _, _, memory in batch._engine.arrays()}
    assert memoryview(memory["ended"]).readonly
    assert not memoryview(memory["actions"]).readonly


def test_whoever_writes_all_the_same_changes_no_flight(short: dict[str, Any]) -> None:
    """PyTorch does not look at the mark that says that an array is read-only."""
    # With earlier values and all kinds of ends, so that everything is in use.
    task = {**short, "observation": [{"term": "velocity", "history": 3}, "target_offset"]}
    for autoreset in ("same_step", "next_step", "disabled"):
        batch, quiet = (Batch(task, envs=20, threads=2, autoreset=autoreset) for _ in range(2))
        for call in range(80):
            for name in set(ARRAYS) - WRITABLE:
                tensor = torch.from_dlpack(getattr(batch, name))
                # Also patterns that no `bool` of Rust has.
                tensor.view(torch.uint8).fill_(5 + call)
            for each in (batch, quiet):
                if call == 40:
                    each.reset()
                if autoreset == "disabled" and call % 20 == 19:
                    each.reset_some(np.arange(20) % 2 == 0)
            # A step writes nothing for an environment that waits for a reset.
            flies = quiet.reasons == 0 if autoreset == "disabled" else np.ones(20, np.bool_)
            for each in (batch, quiet):
                each.step(np.full(each.actions.shape, 0.4))
            for name in (name for name in ARRAYS if "final" not in name):
                seen, expected = getattr(batch, name), getattr(quiet, name)
                assert np.array_equal(seen[flies], expected[flies]), name
            over = quiet.ended | quiet.timed_out
            if autoreset == "same_step" and over.any():
                for name in (name for name in ARRAYS if "final" in name):
                    assert np.array_equal(getattr(batch, name)[over], getattr(quiet, name)[over])
        assert quiet.episodes.min() > 0


def test_arrays_outlive_their_batch() -> None:
    batch = Batch("hover", envs=512, seed=3)
    batch.step()
    kept = [getattr(batch, name) for name in ARRAYS]
    copies = [array.copy() for array in kept]
    tensor = torch.from_dlpack(batch.observations)
    del batch
    gc.collect()
    # Other batches would take the memory if it were free.
    others = [Batch("hover", envs=512, seed=seed) for seed in range(8)]
    for array, copy in zip(kept, copies, strict=True):
        assert np.array_equal(array, copy)
    assert np.array_equal(tensor.numpy(), copies[ARRAYS.index("observations")])
    actions = kept[ARRAYS.index("actions")]
    actions[...] = 1
    assert not any((other.actions == 1).any() for other in others)


def test_memory_is_free_when_nobody_uses_it() -> None:
    resource = pytest.importorskip("resource")

    def most() -> int:
        size = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        return size if sys.platform == "darwin" else size * 1024

    def one() -> int:
        batch = Batch("hover", envs=20_000, threads=1)
        # The state of the engine is larger still.
        return sum(getattr(batch, name).nbytes for name in ARRAYS)

    for _ in range(3):
        one()
    before = most()
    # Enough that a leak would be far above what the allocator of the system keeps.
    size = sum(one() for _ in range(80))
    assert most() - before < size / 4


def long_step(threads: int = 1) -> Batch:
    """A batch of which one step takes a few tenths of a second."""
    task = {**rustaerial.load_task("hover"), "steps_per_action": 1000, "time_limit": 1000}
    return Batch(task, envs=512, threads=threads)


def test_other_threads_run_during_a_step() -> None:
    batch = long_step()
    ticks: list[float] = []
    is_over = threading.Event()

    def tick() -> None:
        while not is_over.is_set():
            ticks.append(time.perf_counter())
            time.sleep(0.001)

    thread = threading.Thread(target=tick)
    thread.start()
    begin = time.perf_counter()
    batch.step()
    end = time.perf_counter()
    is_over.set()
    thread.join()
    # Without the first and last hundredth, in which Python itself could have switched.
    margin = (end - begin) / 100
    during = [moment for moment in ticks if begin + margin < moment < end - margin]
    assert end - begin > 0.05, "the step is too short to tell"
    assert len(during) > 10


def test_a_second_thread_cannot_step_at_the_same_time() -> None:
    batch = long_step()
    thread = threading.Thread(target=batch.step)
    thread.start()
    time.sleep(0.02)
    with pytest.raises(rustaerial.EngineError, match="another call is still running"):
        batch.step()
    thread.join()
    batch.step()


def test_reading_and_writing_during_steps_breaks_nothing(short: dict[str, Any]) -> None:
    batch = Batch(short, envs=256, threads=4)
    is_over = threading.Event()
    problems: list[str] = []

    def disturb() -> None:
        random = np.random.default_rng(0)
        while not is_over.is_set():
            batch.actions[...] = random.uniform(-2, 2, batch.actions.shape)
            batch.actions[0, 0, 0] = np.nan
            for name in ("ended", "timed_out", "started", "term_ends"):
                if (np.array(getattr(batch, name)).view(np.uint8) > 1).any():
                    problems.append(name)
            batch.observations.sum()

    threads = [threading.Thread(target=disturb) for _ in range(2)]
    for thread in threads:
        thread.start()
    for _ in range(1500):
        batch.step()
        if (batch.reasons >= len(batch.reason_names)).any():
            problems.append("reasons")
    is_over.set()
    for thread in threads:
        thread.join()
    assert not problems
    assert np.isfinite(batch.observations).all()


@pytest.mark.skipif(not hasattr(os, "fork"), reason="only some systems can fork")
@pytest.mark.filterwarnings("ignore:.*fork.*:DeprecationWarning")
def test_a_forked_process_is_told_instead_of_waiting_for_ever() -> None:
    batch = Batch("hover", envs=64, threads=2)
    child = os.fork()
    if child == 0:
        try:
            batch.step()
        except rustaerial.EngineError as error:
            os._exit(7 if "forked" in str(error) else 8)
        os._exit(9)
    assert os.waitstatus_to_exitcode(os.waitpid(child, 0)[1]) == 7
    batch.step()


@pytest.mark.skipif(not hasattr(os, "fork"), reason="only some systems can fork")
@pytest.mark.filterwarnings("ignore:.*fork.*:DeprecationWarning")
def test_a_forked_process_can_drop_the_old_and_make_new_ones() -> None:
    """After the parent has used threads, and so has waited for some."""
    batch: Batch | None = Batch("hover", envs=64, threads=3)
    assert batch is not None
    batch.step()
    drone: Any = rustaerial.Simulation(rustaerial.example("quadrotor.xml"), copies=64, threads=3)
    drone.step(5)
    child = os.fork()
    if child == 0:
        batch = drone = None
        gc.collect()
        new = Batch("hover", envs=64, threads=3)
        new.step()
        good = new.threads == 3 and bool(np.isfinite(new.observations).all())
        del new
        os._exit(7 if good else 8)
    assert os.waitstatus_to_exitcode(os.waitpid(child, 0)[1]) == 7
    batch.step()
    drone.step(5)
