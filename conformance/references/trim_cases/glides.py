"""Straight glides of our own sailplane."""

from . import ALL, LONGITUDINAL, Case, Free

CASES = [
    Case(
        f"the sailplane glides at {speed} m/s",
        "sailplane",
        {
            "speed": speed,
            "climb angle": Free(-0.05, -0.5, 0.5),
            "angle of attack": Free(0.0, -0.2, 0.2),
        },
        {"fcs/elevator-pos-rad": Free(0.0, -0.5, 0.5)},
        LONGITUDINAL,
        longitudinal=True,
    )
    for speed in (20.0, 27.0, 45.0)
] + [
    Case(
        "the sailplane glides with a sideslip",
        "sailplane",
        {
            "speed": 27.0,
            "sideslip": 0.08,
            "climb angle": Free(-0.05, -0.5, 0.5),
            "angle of attack": Free(0.0, -0.2, 0.2),
            "bank": Free(0.0, -0.5, 0.5),
        },
        {
            "fcs/elevator-pos-rad": Free(0.0, -0.5, 0.5),
            "fcs/left-aileron-pos-rad": Free(0.0, -0.5, 0.5),
            "fcs/rudder-pos-rad": Free(0.0, -0.5, 0.5),
        },
        ALL,
        given={"fcs/speedbrake-pos-norm": 0.3},
    )
]
