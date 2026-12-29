"""Makes fluid.csv: MuJoCo's fluid forces on random bodies, and their derivatives.

MuJoCo runs as a separate program, in the version of
conformance/references/requirements.txt.

    python fluid.py --write
    python fluid.py --check

Each case is a free body with a second body fixed to it. Both have a mass and up
to two ellipsoids, so that all rules for which body gets which model are used.
"""

import math
import random
import sys
from pathlib import Path

import mujoco
import numpy as np

# For the module that all scripts with reference programs share.
sys.path.insert(0, str(Path(__file__).resolve().parents[4] / "conformance/references"))
from common import store

CASES = 160
HEADER = f"""\
# Fluid forces of MuJoCo {mujoco.__version__} on random bodies, made by fluid.py.
#
# One case per line, SI units, quaternions scalar first:
#   attitude (4), angular velocity in body axes (3), velocity in world axes (3),
#   wind (3), density, viscosity,
#   the free body, then the body fixed to it, each as
#     position (3) and attitude (4) in the parent (nothing for the free body),
#     mass, centre (3), principal moments (3), attitude of the principal axes (4),
#     number of ellipsoids, and for each
#       position (3), attitude (4), semi-axes (3), coefficients (5),
#   the sum of all fluid forces (qfrc_fluid): torque about the origin of the free
#     body (3) and force (3), in its axes,
#   minus the symmetric part of the derivative by angular velocity and velocity,
#     in body axes (qDeriv): the 21 elements on and above the diagonal, by rows.
"""


def short(value):
    """Few digits keep the file small; MuJoCo gets exactly the rounded number."""
    return float(f"{value:.5g}")


class Sampler:
    def __init__(self, case):
        self.case = case
        self.random = random.Random(f"rustaerial fluid {case}")

    def vector(self, size):
        return [short(self.random.gauss(0, size)) for _ in range(3)]

    def quaternion(self):
        return [short(self.random.gauss(0, 1)) for _ in range(4)]

    def logarithmic(self, low, high):
        return short(math.exp(self.random.uniform(math.log(low), math.log(high))))

    def fluid(self):
        kind = self.case % 5
        if kind == 0:
            return 1.225, 1.8e-5  # air
        if kind == 1:
            return 1000.0, 1e-3  # water
        if kind == 2:
            return self.logarithmic(1e-3, 1e3), 0.0
        if kind == 3:
            return 0.0, self.logarithmic(1e-5, 10)
        return self.logarithmic(1e-3, 1e3), self.logarithmic(1e-5, 10)

    def mass(self):
        mass = self.logarithmic(1e-3, 100)
        a, b, c = (self.logarithmic(0.01, 1) ** 2 * mass / 12 for _ in range(3))
        if self.random.random() < 0.15:
            c = 0.0  # a flat plate, one side of the box is zero
        moments = [b + c, a + c, a + b]
        return [mass, *self.vector(0.1), *moments, *self.quaternion()]

    def ellipsoid(self):
        size = self.logarithmic(1e-3, 1)
        axes = [short(size * self.logarithmic(0.03, 1)) for _ in range(3)]
        shape = self.random.random()
        if shape < 0.1:
            axes = [size] * 3
        elif shape < 0.2:
            axes[1] = axes[0]
        elif shape < 0.3:
            axes[self.random.randrange(3)] = short(size * 1e-4)  # a sheet
        coefficients = [short(self.random.uniform(0, 2)) for _ in range(5)]
        if self.random.random() < 0.2:
            coefficients = [0.5, 0.25, 1.5, 1.0, 1.0]  # the defaults
        return [*self.vector(0.2), *self.quaternion(), *axes, *coefficients]


def xml(tag, **attributes):
    """An element; the caller closes it."""
    text = " ".join(f'{k}="{join(v) if isinstance(v, list) else v}"' for k, v in attributes.items())
    return f"<{tag} {text}"


def join(values):
    return " ".join(repr(float(value)) for value in values)


def content(mass, ellipsoids):
    text = ""
    if mass[0] > 0:
        text += xml("inertial", mass=mass[0], pos=mass[1:4], diaginertia=mass[4:7], quat=mass[7:]) + "/>"
    for e in ellipsoids:
        text += xml("geom", type="ellipsoid", mass=0, fluidshape="ellipsoid",
                    pos=e[:3], quat=e[3:7], size=e[7:10], fluidcoef=e[10:]) + "/>"
    return text


def run(case):
    s = Sampler(case)
    density, viscosity = s.fluid()
    attitude = s.quaternion()
    speed = s.logarithmic(1e-3, 30)
    spin = s.vector(s.logarithmic(1e-3, 30))
    velocity, wind = s.vector(speed), s.vector(5) if case % 3 else [0.0] * 3
    if case % 20 == 7:
        spin = [0.0] * 3
    if case % 20 == 13:
        velocity = wind  # no linear airspeed
    if case % 20 == 17:
        # Turned with its axes along those of the world, and moving along one.
        attitude, velocity, wind = [1.0, 0.0, 0.0, 0.0], [0.0, speed, 0.0], [0.0] * 3

    masses = [s.mass(), s.mass()]
    counts = [case % 3, case // 3 % 3]
    if case % 4 == 1:
        # No mass: no force, whether it has ellipsoids or not.
        masses[1] = [0.0] * 7 + [1.0, 0.0, 0.0, 0.0]
    ellipsoids = [[s.ellipsoid() for _ in range(count)] for count in counts]
    place = [*s.vector(0.3), *s.quaternion()]

    model = mujoco.MjModel.from_xml_string(
        "<mujoco>"
        + xml("option", integrator="implicitfast", density=density, viscosity=viscosity, wind=wind)
        + "/><worldbody><body><freejoint/>"
        + content(masses[0], ellipsoids[0])
        + xml("body", pos=place[:3], quat=place[3:]) + ">"
        + content(masses[1], ellipsoids[1])
        + "</body></body></worldbody></mujoco>"
    )
    # The compiler must not have changed what was asked for.
    for body, mass in enumerate(masses, start=1):
        assert model.body_mass[body] == mass[0]
        assert np.allclose(model.body_inertia[body], mass[4:7], rtol=1e-15, atol=0)

    data = mujoco.MjData(model)
    data.qpos[3:7] = np.array(attitude) / np.linalg.norm(attitude)
    data.qvel[:3], data.qvel[3:] = velocity, spin
    mujoco.mj_step(model, data)
    # The step has moved the body, but these still belong to its start.
    applied = data.qfrc_fluid.copy()
    derivative = np.zeros((6, 6))
    for row in range(6):
        for k in range(model.D_rownnz[row]):
            at = model.D_rowadr[row] + k
            derivative[row, model.D_colind[at]] = data.qDeriv[at]

    # From (force in world axes, torque in body axes) to (torque, force), both in
    # body axes.
    rotation = np.zeros(9)
    mujoco.mju_quat2Mat(rotation, np.array(attitude) / np.linalg.norm(attitude))
    change = np.zeros((6, 6))
    change[:3, 3:] = np.eye(3)
    change[3:, :3] = rotation.reshape(3, 3).T
    wrench = change @ applied
    damping = -(change @ derivative @ change.T)
    damping = (damping + damping.T) / 2

    inputs = [*attitude, *spin, *velocity, *wind, density, viscosity]
    for body in range(2):
        inputs += place if body else []
        inputs += [*masses[body], counts[body], *(x for e in ellipsoids[body] for x in e)]
    upper = [damping[i, j] for i in range(6) for j in range(i, 6)]
    numbers = [repr(float(x)).removesuffix(".0") for x in inputs + list(wrench)] + [f"{x:.10g}" for x in upper]
    return ",".join(numbers)


def make():
    return HEADER + "".join(run(case) + "\n" for case in range(CASES))


store(Path(__file__).resolve().with_name("fluid.csv"), make)
