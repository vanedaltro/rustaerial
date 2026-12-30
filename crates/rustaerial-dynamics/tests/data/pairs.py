"""Makes pairs.json, what tests/pairs.rs compares with, or checks it: where random pairs
of shapes touch in MuJoCo.

    python pairs.py --write
    python pairs.py --check

It needs the MuJoCo version of conformance/references/requirements.txt. Run it from
another folder: MuJoCo may write a log file into the current one.

The shapes are not in the file. tests/pairs.rs makes them from the same random numbers in
the same way, with nothing but basic arithmetic, so that they are the same on every
machine.
"""

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

GEOM = mujoco.mjtGeom
FORMS = {
    "plane": GEOM.mjGEOM_PLANE,
    "field": GEOM.mjGEOM_HFIELD,
    "sphere": GEOM.mjGEOM_SPHERE,
    "capsule": GEOM.mjGEOM_CAPSULE,
    "ellipsoid": GEOM.mjGEOM_ELLIPSOID,
    "cylinder": GEOM.mjGEOM_CYLINDER,
    "box": GEOM.mjGEOM_BOX,
    "mesh": GEOM.mjGEOM_MESH,
}
NAMES = list(FORMS)
KINDS = [
    (first, second)
    for index, first in enumerate(NAMES)
    for second in NAMES[max(index, 2) :]
]
# Together a little more than 10,000 pairs.
PAIRS = 310
# Points up to this distance count.
MARGIN = 0.02
# Closer to a limit than this, both answers are right.
UNCLEAR = 1e-5
# The normal and position are stored for one of so many pairs.
PLACED = 10

# All have their centre of mass at the origin, where MuJoCo puts it.
MESHES = [
    # A tetrahedron, and a wedge with faces of three and four corners.
    [[0.3, 0.0, -0.1], [-0.2, 0.25, -0.1], [-0.2, -0.25, -0.1], [0.1, 0.0, 0.3]],
    [[-0.2, -0.2, -0.1], [0.4, -0.2, -0.1], [0.4, 0.2, -0.1], [-0.2, 0.2, -0.1]]
    + [[-0.2, -0.2, 0.2], [-0.2, 0.2, 0.2]],
    # A plate with eight corners that are not on a circle.
    [
        [x, y, z]
        for z in (-0.05, 0.05)
        for x, y in ([0.3, 0.1], [0.12, 0.3], [-0.1, 0.32], [-0.3, 0.15])
        + ([-0.3, -0.1], [-0.12, -0.3], [0.1, -0.32], [0.3, -0.15])
    ],
    # Something round.
    [
        [round(0.3 * v / math.sqrt(x * x + y * y + z * z), 3) for v in (x, y, z)]
        for x in (-2, -1, 1, 2)
        for y in (-3, -1, 1, 3)
        for z in (-3, -1, 1, 3)
    ],
]
# Terrain of 7 by 6 heights, two of which are the lowest and the highest.
ROWS, COLUMNS = 7, 6
FIELD = [0.6, 0.7]
HIGHEST = 16
STEP = 1 / 64
DEPTH = 0.25


class Random:
    """SplitMix64, by Sebastiano Vigna, in the public domain."""

    def __init__(self, seed):
        self.state = seed

    def bits(self):
        mask = (1 << 64) - 1
        self.state = (self.state + 0x9E3779B97F4A7C15) & mask
        z = self.state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & mask
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & mask
        return z ^ (z >> 31)

    def number(self, low, high):
        return low + (high - low) * ((self.bits() >> 11) * 2.0**-53)

    def vector(self, size):
        return np.array([self.number(-size, size) for _ in range(3)])

    def attitude(self):
        while True:
            q = np.array([self.number(-1.0, 1.0) for _ in range(4)])
            square = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]
            if 0.1 < square < 1.0:
                return q / math.sqrt(square)


class Shape:
    """A shape with three sizes as MuJoCo has them. Not all forms use all."""

    def __init__(self, form, size, position, attitude=(1.0, 0.0, 0.0, 0.0), mesh=0):
        self.form, self.size, self.mesh, self.heights = form, size, mesh, None
        self.position, self.attitude = np.array(position), attitude

    def matrix(self):
        w, x, y, z = self.attitude
        return np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
            ]
        )


def random_shape(random, form):
    size, heights, mesh = [random.number(0.05, 0.4) for _ in range(3)], None, 0
    if form == "field":
        heights = [random.bits() % (HIGHEST + 1) for _ in range(ROWS * COLUMNS)]
        heights[:2] = [0, HIGHEST]
    elif form == "mesh":
        mesh = random.bits() % len(MESHES)
    shape = Shape(form, size, random.vector(0.5), random.attitude(), mesh)
    shape.heights = heights
    return shape


def random_pair(random, first, second):
    first, second = random_shape(random, first), random_shape(random, second)
    if first.form == "field":
        # Mostly near its surface.
        between = first.matrix() @ (random.vector(0.5) * [1, 1, 0.3] + [0, 0, 0.45])
    else:
        between = random.vector(0.55)
    second.position = first.position + between
    return first, second


def random_pairs():
    """The pairs of all kinds."""
    for number, kind in enumerate(KINDS):
        random = Random(number)
        yield kind, [random_pair(random, *kind) for _ in range(PAIRS)]


# How two shapes are placed that random numbers would not give.
PLACES = [
    "concentric",
    "concentric and turned",
    "almost concentric",
    "stacked",
    "side by side",
    "edge on edge",
    "nearly edge on edge",
    "thin",
    "small",
    "large",
]


def extent(form, size, axis):
    """How far a shape goes along an axis."""
    if form == "sphere":
        return size[0]
    if form == "capsule":
        return size[0] + (size[1] if axis == 2 else 0.0)
    if form == "cylinder":
        return size[1] if axis == 2 else size[0]
    if form == "mesh":
        return 0.05 if axis == 2 else 0.3
    return size[axis]


def special_pair(first, second, place):
    """Two shapes whose faces, edges and axes are parallel, or whose sizes are extreme."""
    sizes = [[0.2, 0.3, 0.25]] * 2
    if place == "thin":
        # Plates, discs and needles.
        sizes[1] = [0.2, 0.0001, 0.0001] if second == "cylinder" else [0.2, 0.3, 0.0001]
    elif place == "small":
        sizes[1] = [0.0002, 0.0003, 0.00025]
    elif place == "large":
        sizes[0] = [200.0, 300.0, 250.0]

    def beside(axis, depth):
        return extent(first, sizes[0], axis) + extent(second, sizes[1], axis) - depth

    offset, attitude = [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]
    if place == "concentric and turned":
        attitude = [0.8, 0.0, 0.6, 0.0]
    elif place == "almost concentric":
        offset = [1e-9, 0.0, 2e-9]
    elif place == "stacked":
        offset[2] = beside(2, 0.001)
    elif place == "side by side":
        offset[0] = beside(0, 0.001)
    elif place == "edge on edge":
        offset = [beside(0, 0.0), 0.0, beside(2, 0.001)]
    elif place == "nearly edge on edge":
        offset = [beside(0, 0.001), 0.0, beside(2, 0.001)]
    elif place in ("thin", "small"):
        offset = [0.05, 0.02, beside(2, 0.00005)]
    elif place == "large":
        offset = [0.05, 0.02, beside(2, 0.001)]
    # The mesh with parallel faces.
    origin = [0.0, 0.0, 0.0]
    return Shape(first, sizes[0], origin, mesh=2), Shape(second, sizes[1], offset, attitude, 2)


def special_pairs():
    """All kinds of shapes that end, in all places."""
    for kind in KINDS:
        if kind[0] not in ("plane", "field"):
            yield kind, [special_pair(*kind, place) for place in PLACES]


def add(spec, body, shape, name):
    geom = body.add_geom(
        name=name, type=FORMS[shape.form], pos=shape.position, quat=shape.attitude
    )
    # Only what is in the list of pairs.
    geom.contype = geom.conaffinity = 0
    if shape.form == "field":
        field = spec.add_hfield(name=name, nrow=ROWS, ncol=COLUMNS)
        field.size = [*FIELD, HIGHEST * STEP, DEPTH]
        field.userdata = shape.heights
        geom.hfieldname = name
    elif shape.form == "mesh":
        geom.meshname = f"mesh{shape.mesh}"
    elif shape.form == "plane":
        geom.size = [0, 0, 1]
    else:
        geom.size = shape.size


def contacts(pairs, margin, several=False):
    """For each pair the points at which it touches: distance, position and normal.

    `several` asks for all points of flat faces that touch, and not only one.
    """
    spec = mujoco.MjSpec()
    # By default the search stops after 35 iterations, which can be millimetres off for
    # round shapes.
    spec.option.ccd_iterations = 200
    spec.option.ccd_tolerance = 1e-10
    if not several:
        spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_MULTICCD
    for number, vertices in enumerate(MESHES):
        spec.add_mesh(name=f"mesh{number}", uservert=np.array(vertices).flatten())
    for number, shapes in enumerate(pairs):
        names = [f"{number}a", f"{number}b"]
        # MuJoCo leaves out pairs of which none can move.
        body = spec.worldbody.add_body(mass=1, inertia=[1, 1, 1], explicitinertial=True)
        body.add_freejoint()
        add(spec, spec.worldbody, shapes[0], names[0])
        add(spec, body, shapes[1], names[1])
        spec.add_pair(geomname1=names[0], geomname2=names[1], margin=margin, condim=1)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_kinematics(model, data)
    mujoco.mj_collision(model, data)
    assert not any(warning.number for warning in data.warning)
    found = [[] for _ in pairs]
    numbers = {model.geom(f"{number}a").id: number for number in range(len(pairs))}
    for contact in data.contact:
        number = numbers[contact.geom[0]]
        assert model.geom(f"{number}b").id == contact.geom[1]
        found[number].append((contact.dist, *contact.pos, *contact.frame[:3]))
    return found


def is_clear(pair, deepest):
    """Whether there is only one sensible answer for how deep a pair is.

    What is deep in rough terrain can go out in several ways, and the two programs do not
    always take the same. So it must be over the terrain, and not deeper than a fifth of
    a cell.
    """
    first, second = pair
    if first.form != "field":
        return True
    place = first.matrix().T @ (second.position - first.position)
    is_over = all(abs(place[axis]) < FIELD[axis] for axis in (0, 1))
    return is_over and place[2] > HIGHEST * STEP and deepest > -0.05


def compare(kind, pairs):
    """What is stored for the pairs of a kind."""
    # With a margin, MuJoCo's points on terrain are not at the lowest point of a shape.
    margin = 0.0 if kind[0] == "field" else MARGIN
    single = contacts(pairs, margin)
    wider = contacts(pairs, margin + UNCLEAR)
    several = contacts(pairs, margin, several=True)
    letters, distances, points, places = "", [], "", []
    for number, (pair, found) in enumerate(zip(pairs, single)):
        points += chr(ord("0") + len(several[number]))
        if not found:
            letters += "?" if wider[number] else "."
            continue
        distance, *place = min(found)
        if min(abs(distance), abs(distance - margin)) < UNCLEAR:
            letters += "?"
        elif not is_clear(pair, distance):
            letters += "x"
        else:
            letters += "o"
            distances.append(round(distance, 7))
            if number % PLACED == 0:
                places.append([number] + [round(float(value), 7) for value in place])
    return {
        "forms": kind,
        "margin": margin,
        # For each pair: . for no contact, ? if it is too close to say, x if they touch in
        # a way that can be told in several ways, and o for all others that touch.
        "touch": letters,
        # The number of points of each pair, as the character so far after 0.
        "points": points,
        # For each o the least distance, if there is only one point.
        "distances": distances,
        # For some of these the number of the pair, and the position and normal.
        "places": places,
    }


def make():
    world = {
        "meshes": MESHES,
        "rows": ROWS,
        "columns": COLUMNS,
        "half_lengths": FIELD,
        "depth": DEPTH,
        "step": STEP,
        "highest": HIGHEST,
        "pairs": PAIRS,
        "places": PLACES,
    }
    lines = [f'"{key}": {json.dumps(value)}' for key, value in world.items()]
    for name, rows in [
        ("random", [compare(*group) for group in random_pairs()]),
        ("special", [special(*group) for group in special_pairs()]),
    ]:
        text = ",\n".join(json.dumps(row).replace(' "places"', '\n  "places"') for row in rows)
        lines.append(f'"{name}": [\n{text}\n]')
    return "{\n" + ",\n".join(lines) + "\n}\n"


def special(kind, pairs):
    """The least distance of each pair, or null if there is no contact."""
    found = [min(points)[0] if points else None for points in contacts(pairs, MARGIN)]
    found = [distance if distance is None else round(distance, 7) for distance in found]
    return {"forms": kind, "distances": found}


if __name__ == "__main__":
    # The search ends when the distance is right, and then the direction to a round shape
    # still depends on the last digits.
    store(
        Path(__file__).with_name("pairs.json"),
        make,
        tolerance=lambda line: 5e-5 if '"places"' in line else 1e-6,
    )
