"""A model without a task."""

from __future__ import annotations

import csv
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

import rustaerial
from rustaerial import Simulation

QUADROTOR = rustaerial.example("quadrotor.xml")
HOVER = {"actuator/*/control": 1.2 * 9.81 / 4}
HEIGHT = "body/chassis/position/z"


def test_hover() -> None:
    simulation = Simulation(QUADROTOR, HOVER, settle_rotors=True)
    summary = simulation.run(2.0)
    assert (summary.end, summary.steps, summary.failures) == ("completed", 1000, [])
    assert simulation.time == 2.0
    assert simulation[HEIGHT] == pytest.approx(1, abs=1e-3)
    position = simulation["body/chassis/position"]
    assert isinstance(position, np.ndarray) and position.shape == (3,)
    assert simulation.info["rotors"] == 4
    assert "quadrotor" in repr(simulation)


def test_values_have_names_and_can_be_changed() -> None:
    simulation = Simulation(QUADROTOR, copies=3)
    assert any(info.path == "battery/pack/charge_left" for info in simulation.search("battery"))
    assert len(simulation.read_all("rotor/*/speed")) == 4
    simulation["body/chassis/mass"] = np.float32(1.5)
    assert simulation["body/chassis/mass"] == 1.5
    simulation.change({HEIGHT: 3}, copy=1)
    assert simulation.read_copies(HEIGHT).tolist() == [1, 3, 1]
    simulation["body/chassis/position"] = np.array([0, 0, 2])
    assert simulation.read_copies("body/chassis/position").tolist() == [[0, 0, 2]] * 3
    simulation.step(10)
    simulation.reset()
    assert simulation.time == 0 and simulation[HEIGHT] == 2


def test_wind_changes_during_a_flight() -> None:
    model = QUADROTOR.read_text().replace(
        '<aerial version="1">',
        """<aerial version="1"><atmosphere/><wind><turbulence wind_speed="0 m/s"/>
        <gust name="side" velocity="0 6 0 m/s" rise="0.05 s" hold="1 s" begin="waits"/></wind>""",
    )
    simulation = Simulation(
        model, HOVER, copies=2, settle_rotors=True, text_folder=QUADROTOR.parent
    )
    speeds = []
    for change in [
        {},
        {"air/wind": [5, 0, 0]},
        {"gust/side/running": True},
        {"air/turbulence/wind_speed": 10},
    ]:
        simulation.change(change, copy=None)
        simulation.run(0.1)
        speeds.append(simulation.read_copies("body/chassis/wind"))
    assert np.allclose(speeds[0], 0)
    assert np.allclose(speeds[1], [5, 0, 0])
    assert np.allclose(speeds[2], [5, 6, 0])
    # Each copy has its own turbulence.
    assert not np.allclose(speeds[3][0], speeds[3][1])
    warm = simulation["body/chassis/air_density"]
    simulation.change({"air/temperature_offset": 30}, copy=0)
    assert simulation["body/chassis/air_density"] < 0.95 * warm  # type: ignore[operator]
    assert simulation.read_copies("body/chassis/air_density")[1] == pytest.approx(warm, rel=1e-3)


def test_an_aircraft_of_jsbsim(tmp_path: Path) -> None:
    sailplane = rustaerial.example("aircraft/sailplane/sailplane.xml")
    simulation = Simulation(sailplane, {"fcs/elevator-pos-rad": -0.01}, keyframe="launch")
    assert simulation["position/h-sl-ft"] == pytest.approx(500 / 0.3048)
    summary = simulation.run(10.0)
    assert (summary.end, summary.steps) == ("completed", 1200)
    height = simulation["aircraft/sailplane/altitude"]
    assert simulation["position/h-sl-ft"] * 0.3048 == pytest.approx(height, rel=1e-12)
    assert 450 < height < 500
    # Mistakes have the line, as for other models.
    broken = tmp_path / "broken.xml"
    broken.write_text(sailplane.read_text().replace("aero/qbar-psf", "aero/qbar-pfs", 1))
    with pytest.raises(rustaerial.ModelError, match=r"broken\.xml:\d+:\d+: .*qbar-pfs"):
        Simulation(broken)


def test_a_channel_of_a_control_system_is_replaced() -> None:
    courier = rustaerial.example("aircraft/courier/courier.xml")
    flight = Simulation(courier, {"hold/roll-rad": 0.3}, keyframe="launch")
    flight.run(10)
    assert flight["attitude/phi-rad"] == pytest.approx(0.3, abs=0.03)
    # From here on, the pitch is held by Python. The other channels go on.
    flight["hold/pitch-is-on"] = 0
    for _ in range(1200):
        error = flight["attitude/theta-rad"] - 0.1
        order = 1.5 * error + 0.15 * flight["velocities/q-rad_sec"]
        flight["fcs/elevator-pos-rad"] = float(np.clip(order, -0.4, 0.4))
        given = flight["fcs/elevator-pos-rad"]
        flight.step(1)
        assert flight["fcs/elevator-pos-rad"] == given
    assert flight["attitude/theta-rad"] == pytest.approx(0.1, abs=0.05)
    assert flight["attitude/phi-rad"] == pytest.approx(0.3, abs=0.03)
    assert flight["velocities/vt-fps"] == pytest.approx(50, abs=2)


def test_contact_and_touch() -> None:
    simulation = Simulation(QUADROTOR)
    assert simulation.first_touch() is None
    simulation.run(1.5)
    touch = simulation.first_touch()
    assert touch is not None and touch["bodies"] == ["body/world", "body/chassis"]
    assert sum(contact["force"][2] for contact in simulation.contacts()) == pytest.approx(
        1.2 * 9.81, rel=0.05
    )


def test_recording(tmp_path: Path) -> None:
    simulation = Simulation(QUADROTOR, HOVER)
    path = tmp_path / "flight.csv"
    simulation.start_recording(path, [HEIGHT], hertz=100)
    simulation.run(1)
    summary = simulation.finish_recording()
    assert summary["rows"] == 101
    with path.open() as file:
        rows = list(csv.DictReader(file))
    assert float(rows[-1][f"{HEIGHT} [m]"]) == simulation[HEIGHT]
    with pytest.raises(OSError, match=r"flight\.csv"):
        simulation.start_recording(path, [HEIGHT])


def test_mistakes(tmp_path: Path) -> None:
    simulation = Simulation(QUADROTOR)
    with pytest.raises(KeyError) as unknown:
        simulation["body/chasis/mass"]
    assert str(unknown.value).endswith("did you mean 'body/chassis/mass'?")
    derived = next(info.path for info in simulation.search() if info.change == "never")
    for wrong in ({"body/chassis/mass": -1}, {derived: 1}, {HEIGHT: "high"}, {HEIGHT: object()}):
        with pytest.raises(ValueError):
            simulation.change(wrong)
    with pytest.raises(ValueError, match="duration"):
        simulation.run(-1)
    with pytest.raises(FileNotFoundError):
        Simulation("nix.xml")
    with pytest.raises(ValueError, match="list of paths"):
        simulation.start_recording(tmp_path / "a.csv", HEIGHT)
    with pytest.raises(rustaerial.ModelError, match="did you mean") as model:
        Simulation("<mujoco>\n<worldbdy/>\n</mujoco>", text_folder=".")
    assert model.value.problems[0]["line"] == 2


def test_warnings_become_those_of_python() -> None:
    text = (
        "<mujoco><size njmax='5'/><visual/><worldbody/><custom/><extension><plugin/></extension>"
        "</mujoco>"
    )
    with pytest.warns(rustaerial.SimulationWarning):
        Simulation(text, text_folder=".")
    simulation = Simulation(QUADROTOR, {"body/chassis/velocity/x": 1e200})
    with pytest.warns(rustaerial.SimulationWarning, match="copies stopped"):
        summary = simulation.step(3)
    assert summary.end == "failed"


def test_other_threads_run_meanwhile() -> None:
    simulation = Simulation(QUADROTOR, HOVER)
    thread = threading.Thread(target=simulation.run, args=(0.3,), kwargs={"speed": 1.0})
    thread.start()
    time.sleep(0.05)
    with pytest.raises(RuntimeError, match="another call is still running"):
        simulation.step()
    thread.join()
    assert simulation.time == pytest.approx(0.3)


@pytest.mark.skipif(sys.platform == "win32", reason="there a program cannot send itself Ctrl-C")
def test_ctrl_c_ends_a_long_run_and_it_can_go_on() -> None:
    simulation = Simulation(QUADROTOR, HOVER)
    signal.setitimer(signal.ITIMER_REAL, 0.2)
    old = signal.signal(signal.SIGALRM, signal.default_int_handler)
    try:
        with pytest.raises(KeyboardInterrupt):
            simulation.run(1000, speed=1)
    finally:
        signal.signal(signal.SIGALRM, old)
    assert 0.1 < simulation.time < 5
    assert simulation.step().steps == 1


def test_a_load_is_taken_and_dropped() -> None:
    text = """<mujoco><option gravity="0 0 0"/><worldbody>
        <body name="drone"><freejoint/><geom size="0.1" mass="1"/></body>
        <body name="load" pos="0.3 0 0"><freejoint/><geom size="0.1" mass="0.25"/></body>
        </worldbody><equality>
        <weld name="hook" body1="drone" body2="load" relpose="0.1 0 0 1 0 0 0" active="false"/>
        </equality></mujoco>"""
    simulation = Simulation(text, text_folder=".", copies=2)
    simulation["body/load/velocity"] = [0.4, 0, 0]
    simulation.step(5)
    simulation.attach("equality/hook", copy=1)
    assert simulation.read_copies("equality/hook/active").tolist() == [False, True]
    simulation.run(1.0)
    free, held = simulation.read_copies("body/load/velocity/x")
    drone = simulation.read("body/drone/velocity/x", 1)
    assert free == 0.4 and held == pytest.approx(0.08, abs=1e-6)
    assert drone + 0.25 * held == pytest.approx(0.1, rel=1e-9)
    simulation.release("equality/hook")
    assert simulation.read_copies("equality/hook/active").tolist() == [False, False]
    with pytest.raises(rustaerial.UnknownValueError, match="equality/hook"):
        simulation.attach("equality/hok")
