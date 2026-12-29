"""The exact motion of a free body with three different moments of inertia.

Angular velocity by Jacobi elliptic functions: L. D. Landau and E. M. Lifshitz,
Mechanics, paragraph 37. The functions by the arithmetic-geometric mean:
M. Abramowitz and I. Stegun, Handbook of Mathematical Functions, 16.4.
"""

import math

import numpy as np

from common import Problem, read_json, read_toml, sample


def jacobi(argument, parameter):
    """The functions sn, cn and dn, for a parameter m = k^2 below 1."""
    a, b, ratios, factor = 1.0, math.sqrt(1.0 - parameter), [], 1.0
    while abs(a - b) > 1e-15 * a:
        a, b, c = (a + b) / 2.0, math.sqrt(a * b), (a - b) / 2.0
        ratios.append(c / a)
        factor *= 2.0
    angle = factor * a * argument
    for ratio in reversed(ratios):
        angle = (angle + math.asin(ratio * math.sin(angle))) / 2.0
    sn = math.sin(angle)
    return sn, math.cos(angle), math.sqrt(1.0 - parameter * sn * sn)


def turn(axis, angle):
    """The quaternion of a turn about axis 1, 2 or 3."""
    result = np.zeros(4)
    result[0], result[axis] = math.cos(angle / 2.0), math.sin(angle / 2.0)
    return result


def product(a, b):
    w, v = a[0] * b[0] - a[1:] @ b[1:], a[0] * b[1:] + b[0] * a[1:]
    return np.array([w, *(v + np.cross(a[1:], b[1:]))])


def inverse(a):
    return a * [1.0, -1.0, -1.0, -1.0]


class FreeBody:
    """A body whose moments of inertia increase from x to z.

    At the start it turns about x and z only, both positive, and faster about z
    than the motion that separates turning around x from turning around z. The
    solution is simplest from there.
    """

    def __init__(self, moments, attitude, rate):
        i1, i2, i3 = self.moments = np.array(moments, dtype=float)
        if not 0.0 < i1 < i2 < i3:
            raise Problem("the moments of inertia must increase from x to z")
        if rate[1] != 0.0 or min(rate[0], rate[2]) <= 0.0:
            raise Problem("the body must start turning about x and z, both positive")
        momentum = self.moments * rate
        self.momentum = math.sqrt(momentum @ momentum)
        self.energy = momentum @ rate / 2.0
        double, square = 2.0 * self.energy, momentum @ momentum
        # Written so that nearly equal numbers are not subtracted.
        low = i1 * (i3 - i1) * rate[0] ** 2  # 2 E I3 - L^2
        high = i3 * (i3 - i1) * rate[2] ** 2  # L^2 - 2 E I1
        if square <= double * i2:
            raise Problem("the body must turn faster about z")
        self.amplitudes = np.array([rate[0], math.sqrt(low / (i2 * (i3 - i2))), rate[2]])
        self.speed = math.sqrt((i3 - i2) * high / (i1 * i2 * i3))
        self.parameter = (i2 - i1) * low / ((i3 - i2) * high)
        self.nodes, self.weights = np.polynomial.legendre.leggauss(20)
        self.time, self.precession = 0.0, 0.0
        # The body's attitude against axes whose z is the angular momentum.
        self.offset = product(np.array(attitude, dtype=float), inverse(self.relative(0.0)))

    def rate(self, time):
        sn, cn, dn = jacobi(self.speed * time, self.parameter)
        return self.amplitudes * [cn, sn, dn]

    def relative(self, time):
        """Attitude by the Euler angles z-x-z, where L is the z axis."""
        x, y, z = self.moments * self.rate(time)
        tilt = turn(1, math.atan2(math.hypot(x, y), z))
        return product(product(turn(3, self.precession), tilt), turn(3, math.atan2(x, y)))

    def precession_rate(self, time):
        """How fast the body turns around the angular momentum."""
        rate = self.rate(time)
        momentum = self.moments * rate
        return self.momentum * (momentum[:2] @ rate[:2]) / (momentum[:2] @ momentum[:2])

    def attitude(self, time):
        """The attitude at a time that is not before the one of the last call."""
        # The rate is smooth, so 20 points in at most 0.1 rad reach rounding.
        pieces = max(1, math.ceil((time - self.time) * self.momentum / self.moments[0] / 0.1))
        width = (time - self.time) / pieces
        parts = [
            weight * self.precession_rate(self.time + (piece + (node + 1.0) / 2.0) * width)
            for piece in range(pieces)
            for node, weight in zip(self.nodes, self.weights)
        ]
        self.precession += math.fsum(parts) * width / 2.0
        self.time = time
        return product(self.offset, self.relative(time))


def results(case, signals):
    """Samples the exact motion of the only body in model.json."""
    run = read_toml(case / "exact.toml")
    model = read_json(case / "model.json")
    (body,), options, start = model["bodies"], model["options"], model["start"]
    free = (
        [joint["kind"] for joint in body["joints"]] == ["free"]
        and not any(body["joints"][0][key] for key in ("damping", "stiffness", "armature"))
        and not any([*options["gravity"], options["density"], options["viscosity"]])
        and not any([*start["joint_forces"], *start["body_forces"], *body["center"]])
        and body["principal_attitude"] == [1.0, 0.0, 0.0, 0.0]
    )
    if not free:
        raise Problem("the exact motion is only known for one free body without forces")
    motion = FreeBody(
        body["principal_moments"], start["positions"][3:], np.array(start["velocities"][3:])
    )
    velocity = start["velocities"][:3]
    energy = motion.energy + body["mass"] * math.fsum(v * v for v in velocity) / 2.0
    name, count = body["name"], 0

    def advance():
        nonlocal count
        count += 1

    def read():
        # Counted, not added up, so that the time does not drift.
        time = count * run["sample_interval"]
        values = {f"{name}.attitude": motion.attitude(time), "energy": [energy]}
        for axis, rate in zip("xyz", motion.rate(time)):
            values[f"{name}.w{axis}"] = [rate]
        try:
            return [time, *(part for signal in signals for part in values[signal])]
        except KeyError as error:
            raise Problem(f"no exact solution for signal {error}") from error

    return sample(run, run["sample_interval"], advance, read)
