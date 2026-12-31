"""Makes all measurements of the GPU trial on this machine and writes them into one file.

    python measure.py

INSTRUCTIONS.md says what to install before. This needs nothing but Python itself: what else is
needed for the part with PyTorch goes into the folder `.venv` beside this file.

It builds the trial, measures accuracy and speed on the GPU and with the CPU of the same machine,
runs the tests, and compares with the limits that were set before. The file names the processor,
the graphics card, its driver and the system, but no user, computer or folder.
"""

from __future__ import annotations

import argparse
import json
import os
import platform
import re
import shutil
import subprocess
import sys
import venv
from collections.abc import Callable
from pathlib import Path
from typing import Any

HERE = Path(__file__).resolve().parent
REPOSITORY = HERE.parent
LEAST_RUST = (1, 99)
# The number of copies and the factor for which design.md of the change sets the limit.
COPIES, FACTOR, DISTANCE = 16384, 10.0, 1e-4
# The quadcopter and the tree that design.md asks to port. The others are variants of them.
TRIAL_MODELS = ["quadcopter: motors and battery", "tree: drone with arms"]
# The oldest CUDA for which there is this version, because it needs the least new driver.
TORCH, CUDA_INDEX = "torch==2.16.0", "https://download.pytorch.org/whl/cu132"


def output(*command: str) -> str | None:
    """What a program prints, or `None` if it is missing or fails."""
    try:
        done = subprocess.run(command, capture_output=True, text=True, check=True)
    except (OSError, subprocess.CalledProcessError):
        return None
    return done.stdout.strip()


def run(*command: str | Path, folder: Path = HERE, **variables: str) -> None:
    print("$", " ".join(str(part) for part in command), flush=True)
    subprocess.run([str(part) for part in command], cwd=folder, check=True,
                   env=os.environ | variables)  # fmt: skip


def nvidia() -> dict[str, str] | None:
    """What the driver says about the first card. No serial number."""
    names = ["name", "driver_version", "memory.total", "power.limit", "clocks.max.graphics",
             "clocks.max.memory", "pcie.link.gen.max", "pcie.link.width.max"]  # fmt: skip
    text = output("nvidia-smi", f"--query-gpu={','.join(names)}", "--format=csv,noheader")
    if not text:
        return None
    values = [value.strip() for value in text.splitlines()[0].split(",")]
    return dict(zip(names, values, strict=True))


def problems(card: dict[str, str] | None, any_gpu: bool) -> list[str]:
    """What is missing on this machine, all at once."""
    found = []
    version = output("cargo", "--version") or ""
    numbers = re.search(r"(\d+)\.(\d+)", version)
    if not numbers:
        found.append("Rust is missing: https://rustup.rs")
    elif (int(numbers[1]), int(numbers[2])) < LEAST_RUST:
        found.append(f"Rust is too old: {version}. `rustup update stable` brings the newest")
    if sys.version_info < (3, 11):
        found.append("Python 3.11 or later is needed")
    if not card and not any_gpu:
        found.append("nvidia-smi finds no NVIDIA card. With --any-gpu the trial measures another "
                     "one, which says nothing about the limit")  # fmt: skip
    return found


def merge(out: Path, name: str, value: Any) -> None:
    everything = json.loads(out.read_text("utf-8")) if out.exists() else {}
    out.write_text(json.dumps(everything | {name: value}, indent=2) + "\n", "utf-8")


def native_cpu(rounds: int, out: Path) -> None:
    """The CPU once more, compiled for just this processor. What is fastest counts."""
    temporary = out.with_suffix(".native.json")
    # In its own folder, so that the usual build stays as it is.
    target = Path(os.environ["CARGO_TARGET_DIR"]) / "native"
    run("cargo", "run", "--release", "--", "cpu", "--rounds", str(rounds), "--out", temporary,
        RUSTFLAGS="-C target-cpu=native", CARGO_TARGET_DIR=str(target))  # fmt: skip
    merge(out, "cpu_native", json.loads(temporary.read_text("utf-8"))["cpu"])
    temporary.unlink()


def pytorch(is_nvidia: bool, given: argparse.Namespace, out: Path) -> None:
    """Installs PyTorch and rustaerial into `.venv`, and measures the exchange between them."""
    folder = HERE / ".venv"
    python = folder / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    if not python.exists():
        venv.create(folder, with_pip=True)
    pip: list[str | Path] = [python, "-m", "pip", "install", "--disable-pip-version-check"]
    run(*pip, TORCH, *(["--index-url", CUDA_INDEX] if is_nvidia else []))
    run(*pip, "numpy>=2", "maturin==1.17.3")
    wheels = HERE / "wheels"
    # An older wheel would leave open which one is installed.
    shutil.rmtree(wheels, ignore_errors=True)
    run(python, "-m", "maturin", "build", "--release", "--locked", "-i", python, "-m",
        REPOSITORY / "crates/rustaerial-python/Cargo.toml", "-o", wheels)  # fmt: skip
    run(*pip, "--force-reinstall", "--no-deps", *wheels.glob("*.whl"))
    command: list[str | Path] = [python, "exchange.py", "--out", out]
    command += ["--rounds", str(given.rounds)]
    command += ["--copies", "256", "1024"] if given.quick else []
    for name in ("backend", "adapter"):
        if getattr(given, name):
            command += [f"--{name}", getattr(given, name)]
    run(*command)


def fastest(result: dict[str, Any], model: str) -> dict[str, Any]:
    """The setting of the CPU with the least median, whichever build it is from."""
    rows = [row | {"build": build} for build, name in (("usual", "cpu"), ("native", "cpu_native"))
            if name in result
            for row in (result[name].get("result") or result[name])[model]]  # fmt: skip
    best: dict[str, Any] = min(rows, key=lambda row: float(row["ns_per_step"]["median"]))
    return best


def accuracy(result: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """The largest distance after 1 s for every model, with the flight in which it was."""
    models: dict[str, dict[str, Any]] = {}
    for part, kind, key in (
        ("verify", "quadcopter", "max_position_difference_m"),
        ("tree-verify", "tree", "max_difference_of_any_body_m"),
    ):
        for setting, flown in result[part]["result"].items():
            # There the shader does something else than the core, which is not what is judged.
            if setting.endswith("voltage searched closer"):
                continue
            for model, flights in flown.items():
                for flight in ("flight of 1 s", "wild flight of 1 s"):
                    far = flights[flight][key]
                    name = f"{kind}: {model}"
                    if name in models and far <= models[name]["largest_distance_in_m"]:
                        continue
                    models[name] = {
                        "largest_distance_in_m": far,
                        "is_within_limit": far <= DISTANCE,
                        "in": f"{setting}, {flight}",
                    }
    return models


def limits(result: dict[str, Any]) -> dict[str, Any]:
    """The limits of design.md beside what was measured here. Whether to go is for people."""
    found: dict[str, Any] = {}
    speeds = {"quadcopter": ("speed", "euler"), "tree": ("tree-speed", "drone with arms, euler")}
    for model, (part, name) in speeds.items():
        rows = result[part]["result"][name]["against_cpu"]["rows"]
        row = next((row for row in rows if row["copies"] == COPIES), None)
        if not row:
            continue
        cpu = fastest(result, model)
        # The CPU was measured twice, there in turns with the GPU. The better one counts.
        best = min(cpu["ns_per_step"]["median"], row["cpu_ns_per_step"]["median"])
        times = best / row["gpu_ns_per_step"]["median"]
        found[f"speed, {model}"] = {
            "times_as_fast_as_all_cores": times,
            "limit": FACTOR,
            "met_on_this_machine": times >= FACTOR,
            "fastest_setting_of_the_cpu": f"{cpu['setting']}, {cpu['build']} build",
        }
    models = accuracy(result)
    # design.md does not say for which models the limit holds, so both readings are given.
    readings = {"the two models of the trial": TRIAL_MODELS, "all models": list(models)}
    for reading, names in readings.items():
        worst = max(names, key=lambda name: float(models[name]["largest_distance_in_m"]))
        found[f"accuracy, {reading}"] = {
            "largest_distance_in_m": models[worst]["largest_distance_in_m"],
            "limit": DISTANCE,
            "met_on_this_machine": all(models[name]["is_within_limit"] for name in names),
            "worst_model": worst,
            "models": len(names),
            "models_that_miss": [name for name in names if not models[name]["is_within_limit"]],
        }
    found["accuracy of each model"] = models
    return found


def show(found: dict[str, Any]) -> None:
    print("\nThe limits on this machine:")
    for name, one in found.items():
        if "limit" not in one:
            continue
        value = next(iter(one.values()))
        met = "met" if one["met_on_this_machine"] else "NOT MET"
        print(f"  {name}: {value:.3g} (limit {one['limit']:g}) {met}")
        for miss in one.get("models_that_miss", []):
            far = found["accuracy of each model"][miss]
            print(f"    {miss}: {far['largest_distance_in_m']:.2g} m in {far['in']}")
    print("  For which models the limit of accuracy holds is not decided, see INSTRUCTIONS.md.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=HERE / "results/this-machine.json")
    parser.add_argument("--backend", default="", help="vulkan (default with NVIDIA), dx12, metal")
    parser.add_argument("--adapter", default="", help="a part of the name of the graphics card")
    parser.add_argument("--any-gpu", action="store_true", help="also without an NVIDIA card")
    parser.add_argument("--without-pytorch", action="store_true", help="saves about 5 GB")
    parser.add_argument("--quick", action="store_true",
                        help="only shows that everything works; the numbers mean nothing")  # fmt: skip
    given = parser.parse_args()
    card = nvidia()
    missing = problems(card, given.any_gpu)
    if missing:
        raise SystemExit("\n".join(missing))
    if card and not given.any_gpu:
        given.backend = given.backend or "vulkan"
        given.adapter = given.adapter or "nvidia"
    if card and "laptop" in card["name"].lower():
        print("Note: the limit is for a desktop card. This is one of a laptop.")
    # Also the wheel is built in this folder, and not in that of the project.
    os.environ.setdefault("CARGO_TARGET_DIR", str(HERE / "target"))
    given.rounds = 1 if given.quick else 9
    out: Path = given.out.resolve()
    out.parent.mkdir(parents=True, exist_ok=True)
    out.unlink(missing_ok=True)

    options: list[str | Path] = ["--rounds", str(given.rounds), "--out", out]
    for name in ("backend", "adapter"):
        if getattr(given, name):
            options += [f"--{name}", getattr(given, name)]
    # The small number of copies leaves out the 16,384 of the limits.
    few = ["--copies", "64"] if given.quick else []
    variables = {"TRIAL_BACKEND": given.backend, "TRIAL_ADAPTER": given.adapter}
    parts: list[tuple[str, Callable[[], None]]] = [
        ("measurements", lambda: run("cargo", "run", "--release", "--", "all", *options, *few)),
        ("tests", lambda: run("cargo", "test", "--release", **variables)),
        ("CPU, native build", lambda: native_cpu(given.rounds, out)),
    ]
    if not given.without_pytorch:
        parts.append(("PyTorch", lambda: pytorch(card is not None, given, out)))
    done = {}
    for name, part in parts:
        print(f"\n== {name}", flush=True)
        try:
            part()
            done[name] = "done"
        except (OSError, subprocess.CalledProcessError) as error:
            # Only the kind, because a message can have the name of a folder. The rest goes on:
            # each part is of use by itself.
            done[name] = f"failed: {type(error).__name__}"
            print(f"{name} failed: {error}", file=sys.stderr)
        merge(out, "parts", done)
    merge(out, "nvidia", card)
    merge(out, "system", {"system": platform.system(), "release": platform.release()})
    merge(out, "is_quick", given.quick)
    result = json.loads(out.read_text("utf-8"))
    if done["measurements"] == "done" and not given.quick:
        found = limits(result)
        merge(out, "limits", found)
        show(found)
    print("\nParts:", ", ".join(f"{name} {state}" for name, state in done.items()))
    print(f"Everything is in {out}")
    if any(state != "done" for state in done.values()):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
