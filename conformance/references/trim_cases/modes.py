"""The modes of JSBSim's own trim: an electric aircraft in the air, and wheels on the ground.

Our courier gets a control system that passes on the commands which JSBSim moves. JSBSim's own trim
does not glide, so aircraft without an engine are in the other files.
"""

from pathlib import Path

from . import INERTIA, Mode, slow

COMMANDS = Path(__file__).with_name("commands.xml").read_text(encoding="utf-8")
COMMANDS = COMMANDS[COMMANDS.index("<flight_control") :]
COURIER = {
    "aircraft": "courier",
    "has_engine": True,
    "edits": (
        ("aircraft/courier/courier.xml", "<flight_control.*?</flight_control>", COMMANDS),
        ("aircraft/courier/Engines/propeller.xml", INERTIA, slow(6e-5)),
    ),
}

# The ranges are the limits that JSBSim has.
LONGITUDINAL = {
    "aero/alpha-rad": 0.436,
    "fcs/throttle-cmd-norm": 1.0,
    "fcs/pitch-trim-cmd-norm": 2.0,
}
SURFACES = {"fcs/aileron-cmd-norm": 2.0, "fcs/rudder-cmd-norm": 2.0}
FULL = LONGITUDINAL | SURFACES | {"attitude/phi-rad": 1.05}
TURN = LONGITUDINAL | SURFACES | {"aero/beta-rad": 1.05}
PULL_UP = FULL | {"aero/beta-rad": 1.05}
GROUND = {"attitude/theta-rad": 0.175, "attitude/phi-rad": 1.05, "position/h-sl-ft": 30.0}

# Those of JSBSim's pull-up, whose load factor is that of the lift alone.
BY_LOAD_FACTOR = [
    [{"load factor": 1.5}, "angle of attack"],
    ["forward", "throttle"],
    ["pitch", "pitch trim"],
    ["heading to path", "sideslip"],
    ["side", "bank"],
    ["roll", "aileron"],
    ["yaw", "rudder"],
]

CASES = [
    Mode(
        "the courier climbs, longitudinal mode",
        number=0,
        mode="longitudinal",
        flight={"speed": 18.0, "climb angle": 0.05},
        moved=LONGITUDINAL,
        **COURIER,
    ),
    Mode(
        "the courier sinks, full mode",
        number=1,
        mode="full",
        flight={"speed": 18.0, "climb angle": -0.05},
        moved=FULL,
        **COURIER,
    ),
    Mode(
        "the courier cruises at 2500 m, full mode",
        number=1,
        mode="full",
        flight={"speed": 20.0},
        moved=FULL,
        height=2500.0,
        **COURIER,
    ),
    *(
        Mode(
            f"the courier turns with a bank of {bank}, turn mode",
            number=5,
            mode="turn",
            flight={"speed": 19.0, "bank": bank},
            moved=TURN,
            **COURIER,
        )
        for bank in (0.5, -0.5)
    ),
    Mode(
        "the courier pulls up, by the load factor as in JSBSim",
        number=3,
        mode={"load factor of a pull-up": 1.5, "pairs": BY_LOAD_FACTOR},
        flight={"speed": 19.0},
        load_factor=1.5,
        moved=PULL_UP,
        **COURIER,
    ),
    Mode(
        "the courier pulls up, so that it is steady",
        number=3,
        mode={"load factor of a pull-up": 1.5},
        flight={"speed": 19.0},
        load_factor=1.5,
        moved=PULL_UP,
        # Here the part of the thrust across the path counts, which is 0.25 % of the weight.
        allowed=1e-3,
        **COURIER,
    ),
    Mode(
        "the F450 on the ground, ground mode",
        "F450",
        number=2,
        mode="ground",
        flight={},
        moved=GROUND,
        height=0.16,
        is_published=True,
    ),
    Mode(
        "the c172x on its wheels, ground mode",
        "c172x",
        number=2,
        mode="ground",
        flight={},
        moved=GROUND,
        height=1.3,
        is_published=True,
    ),
]
