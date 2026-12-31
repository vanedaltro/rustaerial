"""Trainings that are watched. The watchers here are written with nothing but the page about the
format, which `crates/rustaerial-watch` has. The tests of that crate have more kinds of them."""

from __future__ import annotations

import json
import os
import socket
import subprocess
import sys
import tempfile
import textwrap
import time
import tomllib
from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
import pytest

import rustaerial

TRAINING = Path(__file__).parents[3] / "training"
sys.path.insert(0, str(TRAINING))

import train  # noqa: E402

needs_sockets = pytest.mark.skipif(
    not hasattr(socket, "AF_UNIX"), reason="Python has no local sockets on this system"
)


@pytest.fixture
def folder() -> Iterator[Path]:
    """A place for sockets, whose paths must be short."""
    with tempfile.TemporaryDirectory(prefix="ra") as place:
        yield Path(place) / "t"
    while opened:
        one = opened.pop()
        if isinstance(one, subprocess.Popen):
            one.kill()
            one.communicate()
        else:
            one.close()


# What the tests leave open, until each has ended.
opened: list[Any] = []


class Watcher:
    def __init__(self, path: Path, env: int | None = None) -> None:
        self.socket = socket.socket(socket.AF_UNIX)
        self.socket.settimeout(20)
        self.socket.connect(str(path))
        self.lines = self.socket.makefile("rb")
        opened.extend([self.socket, self.lines])
        if env is not None:
            self.socket.sendall(json.dumps({"watch": env}).encode() + b"\n")

    def until(self, kind: str) -> Any:
        """The next message of this kind."""
        for line in self.lines:
            [(name, content)] = json.loads(line).items()
            if name == kind:
                return content
        raise EOFError(f"it ended without {kind!r}")


def start(folder: Path, code: str) -> tuple[subprocess.Popen[str], Path]:
    """Runs a training in another process, and finds its socket."""
    before = f"""
        import os, signal, sys, time
        import rustaerial
        broadcast = rustaerial.Broadcast("another", folder={str(folder)!r})
        batch = rustaerial.Batch("hover", envs=64, threads=1)
        broadcast.show(batch)
        print(broadcast.path, flush=True)
    """
    program = textwrap.dedent(before) + textwrap.dedent(code)
    process = subprocess.Popen(
        [sys.executable, "-c", program],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
    )  # fmt: skip
    opened.append(process)
    assert process.stdout
    return process, Path(process.stdout.readline().strip())


@needs_sockets
def test_a_watcher_sees_the_training(folder: Path, short: dict[str, Any]) -> None:
    with rustaerial.Broadcast("a trial", folder=folder) as broadcast:
        batch = rustaerial.Batch(short, envs=32)
        broadcast.show(batch)
        assert folder.stat().st_mode & 0o777 == 0o700
        watcher = Watcher(broadcast.path, env=3)
        training = watcher.until("training")
        assert (training["version"], training["title"], training["envs"]) == (1, "a trial", 32)
        assert training["process"] == os.getpid() and Path(training["model"]).is_file()
        assert training["reasons"] == batch.reason_names
        end = time.monotonic() + 2.5
        steps = episodes = 0
        while time.monotonic() < end:
            batch.step()
            steps += 32
            episodes += int((batch.ended | batch.timed_out).sum())
        points = watcher.until("points")["list"]
        assert points[0]["steps"] > 0 and points[0]["episodes"] > 0
        state = watcher.until("state")
        assert state["env"] == 3 and len(state["numbers"]["positions"]) == 7
    # It ended, and says so.
    last = None
    for line in watcher.lines:
        [(name, content)] = json.loads(line).items()
        last = content if name == "progress" else last
    assert name == "end"
    assert last and (last["steps"], last["episodes"]) == (steps, episodes)
    assert not broadcast.path.exists()
    # The environments do not mind.
    batch.step()
    broadcast.close()
    with pytest.raises(rustaerial.EngineError, match="closed"):
        broadcast.show(batch)


def small() -> dict[str, Any]:
    """The first training of the tutorial, with little work."""
    settings = tomllib.loads((TRAINING / "hover.toml").read_text("utf-8"))
    settings["envs"] = 32
    settings["ppo"] |= {"n_steps": 16, "batch_size": 256, "n_epochs": 2}
    return settings


@needs_sockets
def test_a_policy_is_the_same_whoever_watches(folder: Path, tmp_path: Path) -> None:
    # Some look at it, one does not read, one leaves at once, and one is killed.
    crowd = f"""
        import json, socket, sys, time
        watchers = []
        for env in range(3):
            watcher = socket.socket(socket.AF_UNIX)
            watcher.connect(sys.argv[1])
            watcher.sendall(json.dumps({{"watch": env}}).encode() + b"\\n")
            watchers.append(watcher)
        watchers.pop().close()
        print("there", flush=True)
        while True:
            watchers[0].recv(65536)
    """
    settings = small()
    alone = train.train(settings, 3, tmp_path / "alone", steps=8192, threads=2)
    with rustaerial.Broadcast("crowded", folder=folder) as broadcast:
        process = subprocess.Popen(
            [sys.executable, "-c", textwrap.dedent(crowd), str(broadcast.path)],
            stdout=subprocess.PIPE,
        )
        opened.append(process)
        assert process.stdout and process.stdout.readline() == b"there\n"
        watcher = Watcher(broadcast.path, env=0)
        halfway = []

        class Killing(train.Environments):
            def step_wait(self) -> Any:
                halfway.append(1)
                if len(halfway) == 128:
                    process.kill()
                return super().step_wait()

        with pytest.MonkeyPatch.context() as patch:
            patch.setattr(train, "Environments", Killing)
            watched = train.train(
                settings, 3, tmp_path / "watched", steps=8192, threads=2, broadcast=broadcast
            )
        process.wait()
        assert watcher.until("state")["env"] == 0
    assert len(halfway) == 256
    for name in ("mean", "deviation"):
        assert np.array_equal(getattr(alone, name), getattr(watched, name))
    pairs = zip(alone.weights + alone.offsets, watched.weights + watched.offsets, strict=True)
    assert all(np.array_equal(a, b) for a, b in pairs)


@needs_sockets
def test_only_the_present_environments_are_shown(folder: Path) -> None:
    with rustaerial.Broadcast(folder=folder) as broadcast:
        first, second = rustaerial.Batch("hover", envs=16), rustaerial.Batch("race", envs=16)
        broadcast.show(first)
        watcher = Watcher(broadcast.path)
        assert watcher.until("training")["task"] == "hover"
        first.step()
        broadcast.show(second)
        for _ in range(5):
            first.step()
            second.step()
        training = watcher.until("training")
        assert (training["task"], training["batch"]) == ("race", 2)
    last: Any = None
    for line in watcher.lines:
        last = json.loads(line).get("progress", last)
    assert last["steps"] == 6 * 16


@needs_sockets
def test_a_training_that_ends_or_crashes(folder: Path) -> None:
    # The end of Python is a proper end, without `close`.
    process, path = start(folder, "batch.step(); sys.stdin.read()")
    watcher = Watcher(path)
    watcher.until("training")
    process.communicate(timeout=20)
    watcher.until("end")
    assert not path.exists()

    process, path = start(folder, "while True: batch.step()")
    watcher = Watcher(path)
    watcher.until("progress")
    process.kill()
    process.wait(20)
    with pytest.raises(EOFError):
        watcher.until("end")
    # It could not take its socket away, which disturbs nobody.
    assert path.exists()
    with rustaerial.Broadcast(folder=folder) as broadcast:
        assert broadcast.path != path


@needs_sockets
def test_a_watcher_that_leaves_does_not_end_the_training(folder: Path) -> None:
    """A program can ask to be ended when it writes to somebody who is gone, as `yes | head`."""
    process, path = start(
        folder,
        """
        signal.signal(signal.SIGPIPE, signal.SIG_DFL)
        end = time.monotonic() + 3
        while time.monotonic() < end: batch.step()
        print("survived")
        """,
    )
    while process.poll() is None:
        try:
            watcher = Watcher(path, env=1)
        except OSError:
            break
        # Something is always on its way.
        watcher.socket.close()
        watcher.lines.close()
        time.sleep(0.02)
    out, error = process.communicate(timeout=20)
    assert (process.returncode, out) == (0, "survived\n"), error


@needs_sockets
@pytest.mark.skipif(not hasattr(os, "fork"), reason="there is no fork")
def test_a_fork_leaves_the_socket_to_its_parent(folder: Path) -> None:
    process, path = start(
        folder,
        """
        child = os.fork()
        if child == 0:
            try:
                broadcast.show(batch)
            except rustaerial.EngineError as error:
                assert "fork" in str(error)
                new = rustaerial.Batch("hover", envs=8, threads=1)
                new.step()
                broadcast.close()
                del broadcast, batch
                sys.exit(7)
        assert os.waitpid(child, 0)[1] == 7 << 8
        assert broadcast.path.exists()
        end = time.monotonic() + 2
        while time.monotonic() < end: batch.step()
        """,
    )
    watcher = Watcher(path)
    watcher.until("progress")
    out, error = process.communicate(timeout=20)
    assert process.returncode == 0, error
    watcher.until("end")


def test_the_steps_are_the_same_with_a_broadcast(folder: Path) -> None:
    """Also where Python itself cannot open the socket."""
    batches = [rustaerial.Batch("hover", envs=16, seed=5) for _ in range(2)]
    with rustaerial.Broadcast("same", folder=folder) as broadcast:
        assert broadcast.path.parent == folder
        # As Python writes the text, which doubles the backslashes of Windows.
        assert repr(str(broadcast.path)) in repr(broadcast)
        broadcast.show(batches[1])
        for _ in range(300):
            for batch in batches:
                batch.actions[:] = 0.1
                batch.step()
            assert np.array_equal(batches[0].observations, batches[1].observations)
            assert np.array_equal(batches[0].rewards, batches[1].rewards)
    assert not broadcast.path.exists()
