"""Compares how long a step takes with JSBSim. It tests nothing, so CI does not run it.

    cargo build --release -p rustaerial-cli
    python speed_with_jsbsim.py            our own aircraft
    python speed_with_jsbsim.py <folder>   also aircraft that JSBSim publishes

Both programs fly each aircraft from the same start with fixed commands, one copy on one thread.
JSBSim makes steps of 1/120 s with the integrators that it has without other orders, and Python
calls `run()` for each step, which is part of the time. Ours is `rustaerial bench`.

The lines "parts of ours" are about the same work: copies of the published aircraft, in a folder
that is deleted, without engines that burn fuel and outputs. JSBSim still does more there: it has
an Earth that is round and turns, and sets all properties. The lines "as published" have all parts
in JSBSim, and in ours those that it knows. That is everything for the F450 and our own two.

The order of the programs changes from round to round. Other programs make a step longer and never
shorter, so the least times are compared. The medians show how quiet the machine was.
"""

import json
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree

from common import Problem, check_versions
from glide_with_jsbsim import EXAMPLES, PUBLISHED, USUAL, start
from ground_with_jsbsim import begin, program_for
from with_jsbsim import CHECKSUM, FOLDERS, REPOSITORY, checksum

PROGRAM = REPOSITORY / "target/release/rustaerial"

ROUNDS = 9
# 25 s of a flight, which no aircraft here ends on the ground.
STEPS = 3000
# What our engine does not simulate yet.
OTHERS = ("propulsion", "output", "input")

# It climbs slowly and turns, with its own controller at work.
F450 = {"fcs/ScasEngage": 1.0, "fcs/throttle-cmd-norm": 0.6, "fcs/rudder-cmd-norm": 0.1}


def of_jsbsim(root, name, initial, commands):
    """A function that gives the nanoseconds of a step."""
    folder = tempfile.TemporaryDirectory()
    program = program_for(root, name, folder.name)

    def measure(_folder=folder):
        program.load_ic(initial, True)
        if problem := begin(program):
            raise Problem(f"{name}: {problem}")
        for path, value in commands.items():
            program[path] = value
        before = program["simulation/sim-time-sec"]
        begun = time.perf_counter_ns()
        for _ in range(STEPS):
            program.run()
        taken = time.perf_counter_ns() - begun
        made = (program["simulation/sim-time-sec"] - before) * USUAL
        if abs(made - STEPS) > 0.5:
            raise Problem(f"{name}: JSBSim made {made} steps")
        return taken / STEPS

    return measure


def of_ours(root, name, initial, commands, integrator):
    """The same for our program, which takes the least of some rounds itself."""
    file = root / "aircraft" / name / f"{name}.xml"
    arguments = [PROGRAM, "bench", file, "--json", "--keyframe", initial, "--copies", "1"]
    arguments += ["--threads", "1", "--rounds", "3", "--set", f"simulation/integrator={integrator}"]
    for path, value in commands.items():
        arguments += ["--set", f"{path}={value}"]

    def measure():
        done = subprocess.run(arguments, capture_output=True, text=True, check=False)
        if done.returncode:
            raise Problem(done.stderr)
        (row,) = json.loads(done.stdout)["results"]
        return row["least"]

    return measure


def strip(file):
    """Removes what our engine does not simulate. Names that functions then miss are zero, as they
    are for our engine."""
    tree = ElementTree.parse(file)
    root = tree.getroot()
    for element in list(root):
        if element.tag in OTHERS:
            root.remove(element)
    own = root.find("aerodynamics")
    for _ in range(50):
        tree.write(file, "utf-8", xml_declaration=True)
        done = subprocess.run(
            [PROGRAM, "check", file, "--strict"], capture_output=True, text=True, check=False
        )
        lines = done.stderr.splitlines()
        missing = [line for line in lines if "which nothing" in line or "not simulated" in line]
        names = {name for line in missing for name in re.findall(r"'([^' ]+/[^' ]+)'", line)}
        if not names:
            return
        for name in sorted(names):
            ElementTree.SubElement(own, "property").text = name
    raise Problem(f"{file} has names without an end")


def main():
    try:
        check_versions()
        if len(sys.argv) > 2 or sys.argv[1:2] == ["--help"]:
            sys.exit(f"usage: python {sys.argv[0]} [<folder>]")
        if not PROGRAM.exists():
            raise Problem("build the program first: cargo build --release -p rustaerial-cli")
        flights = [(name, EXAMPLES, name, "launch", {}) for name in ("sailplane", "courier")]
        with tempfile.TemporaryDirectory() as folder:
            for text, is_whole in (("parts of ours", False), ("as published", True)):
                if len(sys.argv) < 2:
                    break
                published = Path(sys.argv[1]).resolve()
                if checksum(published) != CHECKSUM:
                    raise Problem(f"{published} has other files than the pinned ones")
                root = Path(folder) / text.replace(" ", "-")
                for part in FOLDERS:
                    if part != "aircraft":
                        shutil.copytree(published / part, root / part)
                for name, (speed, path, commands) in PUBLISHED.items():
                    beside = root / "aircraft" / name
                    shutil.copytree(published / "aircraft" / name, beside)
                    (beside / "glide.xml").write_text(start(speed, path), "utf-8")
                    if not is_whole:
                        strip(beside / f"{name}.xml")
                    flights.append((f"{name}, {text}", root, name, "glide", commands))
                if is_whole:
                    shutil.copytree(published / "aircraft/F450", root / "aircraft/F450")
                    flights.append((f"F450, {text}", root, "F450", "initGrnd", F450))
            show(flights)
    except Problem as problem:
        sys.exit(f"error: {problem}")


def show(flights):
    print("| Aircraft | JSBSim ns | Ours, RK4 ns | Ours, Euler ns | RK4 | Euler |")
    print("|---|---|---|---|---|---|")
    for title, root, name, initial, commands in flights:
        programs = [
            of_jsbsim(root, name, initial, commands),
            of_ours(root, name, initial, commands, "rk4"),
            of_ours(root, name, initial, commands, "euler"),
        ]
        times = [[], [], []]
        for number in range(ROUNDS):
            for turn in range(3):
                which = (number + turn) % 3
                times[which].append(programs[which]())
        least = [min(found) for found in times]
        cells = [
            f"{first:.0f} ({statistics.median(found):.0f})"
            for first, found in zip(least, times, strict=True)
        ]
        gains = [f"{least[0] / first:.1f} times" for first in least[1:]]
        print(f"| {title} | {' | '.join(cells + gains)} |", flush=True)


if __name__ == "__main__":
    main()
