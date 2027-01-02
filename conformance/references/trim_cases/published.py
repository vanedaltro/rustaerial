"""Aircraft that JSBSim publishes: the F450, which is electric, and glides of two others."""

from . import ALL, INERTIA, LONGITUDINAL, Case, Free, slow

KNOT = 1852.0 / 3600.0

GLIDE = {"climb angle": Free(-0.08, -0.5, 0.5), "angle of attack": Free(0.05, -0.1, 0.25)}
ELEVATOR = {"fcs/elevator-cmd-norm": Free(0.05, -1.0, 1.0)}

C172X = {
    "aircraft": "c172x",
    "is_published": True,
    # JSBSim would try to write this file again in every evaluation.
    "edits": (("aircraft/c172x/c172x.xml", '<output name="JSBout172B.csv".*?</output>', ""),),
}
F450 = {
    "aircraft": "F450",
    "is_published": True,
    "has_engine": True,
    "edits": (("engine/DJI_9450.xml", INERTIA, slow(6.05e-5)),),
}
# Each motor has a command of its own beside that of the pilot.
MOTORS = {f"fcs/cmd{place}_ext_nd": Free(0.6, 0.0, 1.0) for place in ("FR", "AL", "FL", "AR")}
LEANS = {"angle of attack": Free(0.0, -0.8, 0.8), "bank": Free(0.0, -0.8, 0.8)}

CASES = [
    Case(
        "the c172x glides at 80 knots with its engine off",
        flight={"speed": 80.0 * KNOT} | GLIDE,
        controls=ELEVATOR,
        vanish=LONGITUDINAL,
        height=1000.0,
        longitudinal=True,
        **C172X,
    ),
    Case(
        "the c172x glides straight although its load is heavier on the right",
        flight={"speed": 80.0 * KNOT, "bank": Free(0.0, -0.5, 0.5)} | GLIDE,
        controls=ELEVATOR
        | {
            "fcs/aileron-cmd-norm": Free(0.0, -1.0, 1.0),
            "fcs/rudder-cmd-norm": Free(0.0, -1.0, 1.0),
        },
        vanish=ALL,
        height=3000.0,
        **C172X,
    ),
    Case(
        "the sgs126 glides at 45 knots",
        "sgs126",
        {"speed": 45.0 * KNOT} | GLIDE,
        ELEVATOR,
        LONGITUDINAL,
        height=1000.0,
        longitudinal=True,
        is_published=True,
    ),
    *(
        Case(f"the F450 {title}", flight=flight | LEANS, controls=MOTORS, vanish=ALL, **F450)
        for title, flight in {
            "hovers": {"speed": 0.0},
            "hovers, and turns": {"speed": 0.0, "turn rate": 0.5},
            "cruises": {"speed": 8.0},
            "climbs": {"speed": 4.0, "climb angle": 0.5},
            "turns": {"speed": 8.0, "turn rate": 0.4},
            "pulls up": {"speed": 8.0, "pull-up rate": 0.3},
        }.items()
    ),
]
