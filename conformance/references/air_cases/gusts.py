"""Gusts that rise and fall as half a cosine, in all axes that JSBSim has for them."""

from . import Case

# The same formula at the same moments.
SAME = 1e-9
NAMES = {
    "atmosphere/total-wind-north-fps": SAME,
    "atmosphere/total-wind-east-fps": SAME,
    "atmosphere/total-wind-down-fps": SAME,
}
GUST = "atmosphere/cosine-gust"
ELEMENT = '<gust velocity="0 0 0" rise="1" begin="waits"/>'


def gust(name, frame, **others):
    values = {
        "startup-duration-sec": 0.3,
        "steady-duration-sec": 0.2,
        "end-duration-sec": 0.45,
        "magnitude-ft_sec": 25.0,
        "X-velocity-ft_sec": 1.0,
        "Y-velocity-ft_sec": -2.0,
        "Z-velocity-ft_sec": 0.5,
        "frame": frame,
    } | others
    wind = {
        "atmosphere/wind-north-fps": 7.0,
        "atmosphere/gust-north-fps": 2.0,
        "atmosphere/gust-down-fps": -3.0,
    }
    return Case(
        name,
        theirs=wind,
        ours=wind | {"air/density_factor": 1e-3},
        # So high that there is hardly any air, and here even less: our first step would turn the
        # aircraft by 4e-9 rad. JSBSim's does not, because it moves with the rate before it. The
        # gust has the axes of that moment. And JSBSim takes the velocity through the air from
        # the step before, so that is made to stay the same.
        start={"h-sl-ft": 290000.0, "u-fps": 200.0, "v-fps": 12.0, "w-fps": 17.0, "phi-rad": 0.4},
        gravity=1e-9,
        read=NAMES,
        seconds=1.2,
        samples=144,
        wind=ELEMENT,
        then={f"{GUST}/{path}": value for path, value in values.items()} | {f"{GUST}/start": 1.0},
    )


CASES = [
    gust("gust along the axes of the body", 1.0),
    gust("gust along the axes of the path", 2.0),
    gust("gust along the axes of the ground", 3.0),
    # The direction has no length of its own in JSBSim either.
    gust("gust without a steady part", 3.0, **{"steady-duration-sec": 0.0}),
    # JSBSim has no gust in a step that reaches beyond its end. These durations are not whole
    # numbers of steps, so the gust is still strong then.
    gust("gust that ends within a step", 1.0, **{"end-duration-sec": 0.455}),
    gust("gust that falls within a step or two", 3.0, **{"end-duration-sec": 0.012}),
    gust("gust that ends at once", 2.0, **{"steady-duration-sec": 0.205, "end-duration-sec": 0.0}),
    gust(
        "gust that is shorter than a step",
        3.0,
        **{"startup-duration-sec": 0.002, "steady-duration-sec": 0.002, "end-duration-sec": 0.002},
    ),
]
