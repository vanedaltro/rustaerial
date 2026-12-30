"""Makes trees.txt, or checks it: random trees of bodies, and what MuJoCo computes.

    python trees.py --write
    python trees.py --check

It needs the MuJoCo version of conformance/references/requirements.txt. Run it
from another folder: MuJoCo may write a log file into the current one.

Every tree that is made is stored. A warning by MuJoCo stops the program.
"""

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

SEED = 20261229
TREES = 60
SIZES = [1, 2, 3, 4, 5, 6, 7, 9, 13, 20]
STEP = 0.01

HEADER = f"""\
# Random trees of bodies with the results of MuJoCo {mujoco.__version__}. Do not edit.
# Made by trees.py (seed {SEED}). SI units and radians. One item per line:
#   tree <number>, then its options:
#   gravity <3>; timestep; viscosity (only for the line "implicitfast")
#   body <parent> <position 3> <attitude 4> <mass> <centre 3> <moments 3> <their axes 4>
#   joint <kind> <axis 3> <anchor 3> <damping> <stiffness> <rest> <reference> <armature>
#   positions, velocities, joint_forces: the state (qpos, qvel, qfrc_applied)
#   body_force <body> <force 3> <torque 3>: at the centre of mass, world axes
#   point_force <body> <world|body> <force 3> <point 3>: both in these axes
#   new_mass <body> <mass> <centre 3> <moments 3> <their axes 4>
# Results:
#   motion <position 3> <angular velocity 3> <linear velocity 3>: for each body, of
#       its origin; the position in world axes, the velocities in body axes
#   accelerations: qacc
#   new_accelerations: qacc after new_mass
#   euler: qvel after one step with this integrator, without viscosity
#   implicitfast: the same, with viscosity
#   sensitivity: for each velocity, the error of qacc divided by the relative
#       error of the arithmetic; see sensitivity() in trees.py
#   new_sensitivity: the same after new_mass
"""

JOINTS = [
    [],
    ["ball"],
    ["ball"],
    ["hinge"],
    ["hinge"],
    ["hinge"],
    ["hinge"],
    ["slide"],
    ["slide"],
    ["hinge", "hinge"],
    ["slide", "hinge"],
    ["hinge", "slide"],
    ["hinge", "ball"],
    ["ball", "slide"],
    ["slide", "ball"],
    ["hinge", "hinge", "hinge"],
    ["slide", "slide", "slide", "ball"],
    ["slide", "slide", "slide", "hinge", "hinge", "hinge"],
]


def short(values, digits=3):
    """Rounded numbers, so that the file stays small. They are the real input."""
    return " ".join(f"{value:.{digits}g}" for value in np.atleast_1d(values))


def full(values):
    """Numbers with nearly all their digits."""
    return short(values, 15)


def random_mass(rng):
    """Mass, centre, principal moments and their axes."""
    mass = 10 ** rng.uniform(-1, 0.7)
    x, y, z = (10 ** rng.uniform(-1.3, -0.3, 3)) ** 2
    # The moments of a box, which every triangle inequality holds for.
    moments = mass / 3 * np.array([y + z, x + z, x + y])
    numbers = [mass, *rng.normal(0, 0.1, 3), *moments, *rng.normal(size=4)]
    return short(numbers, 4).split()


def random_tree(rng, count, free):
    """A list of (parent, position, attitude, mass, joints), depth first."""
    bodies = []
    while len(bodies) < count:
        number = len(bodies) + 1
        # The next body hangs on the last one or on one of its ancestors.
        parent = len(bodies)
        while parent and rng.random() < 0.35:
            parent = bodies[parent - 1][0]
        kinds = JOINTS[rng.integers(len(JOINTS))]
        if parent == 0 and (rng.random() < 0.5 or (free and number == 1)):
            kinds = ["free"]
        mass = random_mass(rng)
        joints = []
        for kind in kinds:
            some = lambda most: rng.uniform(0, most) if rng.random() < 0.5 else 0.0
            damping, stiffness, armature = some(0.5), some(5.0), some(0.1)
            rest, reference = rng.normal(0, 0.5, 2) if kind in ("hinge", "slide") else (0, 0)
            numbers = [*rng.normal(size=3), *rng.normal(0, 0.2, 3)]
            numbers += [damping, stiffness, rest, reference, armature]
            joints.append((kind, short(numbers).split()))
        place = short(rng.normal(0, 0.3, 3)), short(rng.normal(size=4))
        # Now and then the mass is in a body that is fixed to the moving one.
        if joints and number < count and rng.random() < 0.1:
            bodies.append((parent, *place, ["0"] * 7 + ["1", "0", "0", "0"], joints))
            place = short(rng.normal(0, 0.3, 3)), short(rng.normal(size=4))
            bodies.append((number, *place, mass, []))
        else:
            bodies.append((parent, *place, mass, joints))
    return bodies


def xml(bodies, gravity):
    """The tree as a MuJoCo model."""

    def children(parent):
        text = ""
        for number, (above, position, attitude, mass, joints) in enumerate(bodies, 1):
            if above != parent:
                continue
            text += f'<body pos="{position}" quat="{attitude}">'
            for kind, n in joints:
                text += f'<joint type="{kind}" damping="{n[6]}" stiffness="{n[7]}" armature="{n[10]}"'
                if kind != "free":
                    text += f' pos="{" ".join(n[3:6])}"'
                if kind in ("hinge", "slide"):
                    text += f' axis="{" ".join(n[:3])}" springref="{n[8]}" ref="{n[9]}"'
                text += "/>"
            # Also for a body without mass: MuJoCo would take the position of the
            # body in its parent as its centre of mass.
            text += f'<inertial mass="{mass[0]}" pos="{" ".join(mass[1:4])}"'
            text += f' diaginertia="{" ".join(mass[4:7])}" quat="{" ".join(mass[7:])}"/>'
            text += children(number) + "</body>"
        return text

    return (
        f'<mujoco><compiler angle="radian"/><option gravity="{gravity}" timestep="{STEP}"/>'
        f"<worldbody>{children(0)}</worldbody></mujoco>"
    )


def check_warnings(data):
    if any(warning.number for warning in data.warning):
        sys.exit("MuJoCo gave a warning")


def sensitivity(model, data):
    """How much larger the relative error of the arithmetic is in qacc.

    Both programs solve M a = f. With the scaling S = diag(M)^-1/2, which makes
    metres and radians comparable, a solution by symmetric elimination has an
    error of about n u cond(S M S) |a / S| in a / S, where u is the relative error
    of one operation and n the number of unknowns (N. J. Higham, Accuracy and
    Stability of Numerical Algorithms, chapter 10). The forces are sums of parts
    that can cancel, which adds |(S M S)^-1| times u times the size of the parts.
    """
    matrix = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, matrix)
    scale = 1 / np.sqrt(np.diag(matrix))
    scaled = matrix * np.outer(scale, scale)
    gravity = model.opt.gravity.copy()
    model.opt.gravity[:] = 0
    still = mujoco.MjData(model)
    still.qpos[:], still.qvel[:] = data.qpos, data.qvel
    mujoco.mj_forward(model, still)
    model.opt.gravity[:] = gravity
    parts = np.abs(still.qfrc_bias) + np.abs(data.qfrc_bias - still.qfrc_bias)
    parts += np.abs(data.qfrc_passive) + np.abs(data.qfrc_applied) + np.abs(data.qfrc_smooth)
    for body in range(1, model.nbody):
        applied = np.zeros(model.nv)
        push, point = data.xfrc_applied[body], data.xipos[body]
        mujoco.mj_applyFT(model, data, push[:3], push[3:], point, body, applied)
        parts += np.abs(applied)
    error = np.linalg.cond(scaled) * np.linalg.norm(data.qacc / scale)
    error += np.linalg.norm(np.linalg.inv(scaled), 2) * np.linalg.norm(parts * scale)
    return error * scale


def make_tree(rng, number):
    count = SIZES[number % len(SIZES)]
    while True:
        bodies = random_tree(rng, count, number % 2 == 0 or count == 1)
        # A tree in which nothing can move has no accelerations to compare.
        if any(joints for *_, joints in bodies):
            break
    gravity = short(rng.normal(0, 6, 3))
    model = mujoco.MjModel.from_xml_string(xml(bodies, gravity))
    data = mujoco.MjData(model)
    if list(model.body_parentid[1:]) != [body[0] for body in bodies]:
        sys.exit("MuJoCo has another order of bodies")

    lines = [f"tree {number}", f"gravity {gravity}", f"timestep {STEP}"]
    viscosity = short(rng.uniform(0.1, 2))
    lines.append(f"viscosity {viscosity}")
    for parent, position, attitude, mass, joints in bodies:
        lines.append(f"body {parent} {position} {attitude} {' '.join(mass)}")
        lines += [f"joint {kind} {' '.join(numbers)}" for kind, numbers in joints]

    def state(name, target, spread):
        text = short(rng.normal(0, spread, len(target)))
        target[:] = [float(value) for value in text.split()]
        lines.append(f"{name} {text}")

    state("positions", data.qpos, 1)
    state("velocities", data.qvel, 2)
    state("joint_forces", data.qfrc_applied, 1)
    for body in range(1, count + 1):
        if rng.random() < 0.3:
            text = short(rng.normal(0, 1, 6))
            data.xfrc_applied[body] = [float(value) for value in text.split()]
            lines.append(f"body_force {body} {text}")

    # A force at a point, which MuJoCo turns into forces on the joints.
    body, axes = rng.integers(1, count + 1), ["world", "body"][number // len(SIZES) % 2]
    text = short(rng.normal(0, 1, 6))
    force, point = np.array([float(value) for value in text.split()]).reshape(2, 3)
    lines.append(f"point_force {body} {axes} {text}")
    mujoco.mj_forward(model, data)
    if axes == "body":
        rotation = data.xmat[body].reshape(3, 3)
        force, point = rotation @ force, rotation @ point + data.xpos[body]
    mujoco.mj_applyFT(model, data, force, np.zeros(3), point, body, data.qfrc_applied)

    mujoco.mj_forward(model, data)
    results = []
    for body in range(1, count + 1):
        motion = np.zeros(6)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_XBODY, body, motion, 1)
        results.append(f"motion {short([*data.xpos[body], *motion], 10)}")
    results.append(f"accelerations {full(data.qacc)}")
    results.append(f"sensitivity {short(sensitivity(model, data), 2)}")
    check_warnings(data)

    def copy_state(model):
        other = mujoco.MjData(model)
        for name in ("qpos", "qvel", "qfrc_applied", "xfrc_applied"):
            getattr(other, name)[:] = getattr(data, name)
        return other

    # Part of the mass goes: compile the same tree with another mass.
    heavy = [index for index, body in enumerate(bodies) if float(body[3][0])]
    index = heavy[rng.integers(len(heavy))]
    mass = random_mass(rng)
    lines.append(f"new_mass {index + 1} {' '.join(mass)}")
    changed = list(bodies)
    changed[index] = (*bodies[index][:3], mass, bodies[index][4])
    other_model = mujoco.MjModel.from_xml_string(xml(changed, gravity))
    other = copy_state(other_model)
    mujoco.mj_forward(other_model, other)
    results.append(f"new_accelerations {full(other.qacc)}")
    results.append(f"new_sensitivity {short(sensitivity(other_model, other), 2)}")
    check_warnings(other)

    for name, integrator, viscous in [
        ("euler", mujoco.mjtIntegrator.mjINT_EULER, 0.0),
        ("implicitfast", mujoco.mjtIntegrator.mjINT_IMPLICITFAST, float(viscosity)),
    ]:
        model.opt.integrator, model.opt.viscosity = integrator, viscous
        after = copy_state(model)
        mujoco.mj_step(model, after)
        results.append(f"{name} {full(after.qvel)}")
        check_warnings(after)
    return lines + results


def make():
    rng = np.random.default_rng(SEED)
    lines = [line for number in range(TREES) for line in make_tree(rng, number)]
    return HEADER + "\n".join(lines) + "\n"


store(Path(__file__).resolve().with_name("trees.txt"), make)
