"""What several tests use."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest

import rustaerial

PAIR = """<mujoco>
  <option timestep="0.002"/>
  <asset><model name="drone" file="{file}"/></asset>
  <worldbody>
    <frame pos="0 0.5 0"><attach model="drone" body="chassis" prefix="left_"/></frame>
    <frame pos="0 -0.5 0"><attach model="drone" body="chassis" prefix="right_"/></frame>
  </worldbody>
</mujoco>"""


@pytest.fixture
def pair(tmp_path: Path) -> dict[str, Any]:
    """The hover task with two drones in each environment."""
    model = tmp_path / "pair.xml"
    model.write_text(PAIR.format(file=rustaerial.example("quadrotor.xml").as_posix()))
    return {**rustaerial.load_task("hover"), "model": model, "vehicles": [], "time_limit": 1}


@pytest.fixture
def short() -> dict[str, Any]:
    """The hover task with episodes so short that both kinds of ends happen often."""
    task = {**rustaerial.load_task("hover"), "time_limit": 0.3}
    task["end"] = [{"term": "too_far", "distance": 0.6}]
    return task
