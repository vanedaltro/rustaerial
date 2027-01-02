"""Steady glides without sideslip."""

from . import Case

KNOT = 1852 / 3600

COMMANDS = {
    "fcs/elevator-cmd-norm": (0.0, -1.0, 1.0),
    "fcs/aileron-cmd-norm": (0.0, -1.0, 1.0),
    "fcs/rudder-cmd-norm": (0.0, -1.0, 1.0),
}
SURFACES = {
    "fcs/elevator-pos-rad": (0.0, -0.5, 0.5),
    "fcs/left-aileron-pos-rad": (0.0, -0.5, 0.5),
    "fcs/rudder-pos-rad": (0.0, -0.5, 0.5),
}

CASES = [
    Case(f"the sailplane at {speed} m/s", "sailplane", speed, SURFACES, given=given)
    for speed, given in ((22.0, {}), (27.0, {"fcs/speedbrake-pos-norm": 0.3}), (45.0, {}))
] + [
    Case(
        f"the c172x at {knots} knots without its engine",
        "c172x",
        knots * KNOT,
        COMMANDS,
        is_published=True,
    )
    for knots in (70, 80, 100)
]
