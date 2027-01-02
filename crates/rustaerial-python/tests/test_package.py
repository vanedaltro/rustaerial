"""Types, examples and what is in the package."""

from __future__ import annotations

import runpy
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest

import rustaerial

HERE = Path(__file__).parent
EXAMPLES = HERE.parent / "examples"
REPOSITORY = HERE.parents[2]
PACKAGE = Path(rustaerial.__file__).parent


def check(*command: str, folder: Path) -> None:
    done = subprocess.run(
        [sys.executable, "-m", *command], cwd=folder, capture_output=True, text=True, timeout=300
    )
    assert done.returncode == 0, done.stdout + done.stderr


def test_the_examples_are_models_and_tasks() -> None:
    folder = Path(rustaerial.example("quadrotor.xml")).parent
    kinds = {file.suffix for file in folder.rglob("*") if file.is_file()}
    assert kinds == {".xml", ".toml"}
    assert not (folder / "cad").exists()
    assert not (folder / "assistant-tasks").exists()


def test_types_are_complete(tmp_path: Path) -> None:
    config = str(HERE.parent / "pyproject.toml")
    command = ["mypy", "--config-file", config, "--cache-dir", str(tmp_path), "-p", "rustaerial"]
    check(*command, folder=tmp_path)


@pytest.mark.parametrize("folder", ["crates/rustaerial-python/benches", "training"])
def test_types_of_the_programs(folder: str, tmp_path: Path) -> None:
    files = sorted((REPOSITORY / folder).glob("*.py"))
    # That needs the other simulators.
    names = [str(file) for file in files if file.stem != "other_simulators"]
    assert names
    config = str(HERE.parent / "pyproject.toml")
    check("mypy", "--config-file", config, "--cache-dir", str(tmp_path), *names, folder=tmp_path)


def test_types_match_the_compiled_part(tmp_path: Path) -> None:
    check("mypy.stubtest", "rustaerial._engine", folder=tmp_path)


def test_types_are_seen_by_users(tmp_path: Path) -> None:
    (tmp_path / "good.py").write_text(
        "import rustaerial\n"
        "batch = rustaerial.Batch('hover', envs=2)\n"
        "batch.step(batch.actions * 0.5)\n"
        "time: float = rustaerial.Simulation('a.xml').step(3).time\n"
    )
    check("mypy", "--strict", "--cache-dir", str(tmp_path / "c"), "good.py", folder=tmp_path)
    (tmp_path / "bad.py").write_text("import rustaerial\nrustaerial.Batch('hover', envs='2')\n")
    with pytest.raises(AssertionError, match="arg-type"):
        check("mypy", "--strict", "--cache-dir", str(tmp_path / "c"), "bad.py", folder=tmp_path)


@pytest.mark.parametrize("example", sorted(EXAMPLES.glob("*.py")), ids=lambda path: path.stem)
def test_examples_run(example: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import matplotlib

    monkeypatch.chdir(EXAMPLES)
    matplotlib.use("agg")
    runpy.run_path(str(example), run_name="__main__")


def test_plotting_a_height_takes_at_most_ten_lines() -> None:
    lines = (EXAMPLES / "plot_height.py").read_text().splitlines()
    assert len([line for line in lines if line.strip()]) <= 10


def test_licences_and_types_are_in_the_package() -> None:
    assert (PACKAGE / "py.typed").exists()
    for file in ("LICENSE", "THIRD-PARTY.md", "licenses/Apache-2.0.txt"):
        assert (PACKAGE / "licenses" / file).is_file(), file


def test_a_simulation_needs_no_learning_library() -> None:
    code = (
        "import sys, rustaerial; rustaerial.Batch('hover').step(); "
        "assert not {'gymnasium', 'pettingzoo', 'torch'} & set(sys.modules)"
    )
    subprocess.run([sys.executable, "-c", code], check=True)


@pytest.mark.parametrize("page", ["learning.md", "jsbsim-aircraft.md", "trim.md", "wind.md"])
def test_the_code_in_the_guides_runs(
    page: str, monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    text = (REPOSITORY / "docs" / page).read_text("utf-8")
    blocks = [textwrap.dedent(part.split("```", 1)[0]) for part in text.split("```python\n")[1:]]
    assert blocks
    monkeypatch.chdir(tmp_path)
    for block in blocks:
        exec(compile(block, page, "exec"), {})
