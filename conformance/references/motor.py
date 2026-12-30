"""Motors with propellers on a shared battery, solved in very small steps.

The equations are those of a data sheet, written here without a look at our engine:

    throttle * voltage = resistance * current + speed / speed constant
    torque of the motor = (current - no-load current) / speed constant
    inertia * change of speed = torque of the motor - torque of the propeller
    voltage = open voltage - battery resistance * sum of throttle * current

The open voltage falls on a straight line from full to empty. A speed controller
passes on the share `throttle` of the voltage and loses no power.
"""

import math

from common import Problem, read_json, read_toml, sample

STEP = 1e-5  # s


class Motors:
    def __init__(self, battery, rotors, throttles, density):
        self.battery, self.rotors, self.throttles = battery, rotors, throttles
        self.air = [
            density * rotor["power_coefficient"] * rotor["diameter"] ** 5 / math.tau**3
            for rotor in rotors
        ]

    def rates(self, state):
        """How fast the speeds and the used charge change."""
        *speeds, charge = state
        battery, rotors = self.battery, self.rotors
        drop = battery["full_voltage"] - battery["empty_voltage"]
        open_voltage = battery["full_voltage"] - drop * charge / battery["capacity"]
        # Every current is linear in the voltage, so the voltage follows directly.
        above = open_voltage + battery["resistance"] * sum(
            share * speed / rotor["speed_constant"] / rotor["resistance"]
            for share, speed, rotor in zip(self.throttles, speeds, rotors)
        )
        below = 1.0 + battery["resistance"] * sum(
            share**2 / rotor["resistance"] for share, rotor in zip(self.throttles, rotors)
        )
        voltage = above / below
        result, total = [], 0.0
        for share, speed, rotor, air in zip(self.throttles, speeds, rotors, self.air):
            current = (share * voltage - speed / rotor["speed_constant"]) / rotor["resistance"]
            if current <= 0.0 or charge >= battery["capacity"]:
                raise Problem("these equations need motors that draw current from a battery")
            torque = (current - rotor["no_load_current"]) / rotor["speed_constant"]
            result.append((torque - air * speed * speed) / rotor["inertia"])
            total += share * current
        return [*result, total]

    def advance(self, state, step):
        """A Runge-Kutta step of fourth order."""

        def moved(rates, time):
            return [value + time * rate for value, rate in zip(state, rates)]

        first = self.rates(state)
        second = self.rates(moved(first, step / 2.0))
        third = self.rates(moved(second, step / 2.0))
        fourth = self.rates(moved(third, step))
        return [
            value + step / 6.0 * (a + 2.0 * b + 2.0 * c + d)
            for value, a, b, c, d in zip(state, first, second, third, fourth)
        ]


def solve(run, battery, rotors, throttles, density, step):
    before = [rotor["control_before"] for rotor in rotors]
    # The speeds from before the start, with a battery that stays full: from a slow
    # start until nothing changes any more.
    motors = Motors({**battery, "capacity": math.inf}, rotors, before, density)
    state = [1.0] * len(rotors) + [0.0]
    for _ in range(20_000):
        state = motors.advance(state, 1e-4)
    if max(abs(rate) for rate in motors.rates(state)[:-1]) > 1e-6:
        raise Problem("the motors do not turn steadily before the start")

    motors, count = Motors(battery, rotors, throttles, density), 0
    state = [*state[:-1], 0.0]

    def advance():
        nonlocal state, count
        state, count = motors.advance(state, step), count + 1

    return sample(run, step, advance, lambda: [count * step, *state])


def results(case, signals):
    run = read_toml(case / "motor.toml")
    model = read_json(case / "model.json")
    stand = read_toml(case / read_toml(case / "case.toml")["subject"]["rotors"])
    (battery,), rotors = stand["battery"], stand["rotor"]
    names = [actuator["name"] for actuator in model["actuators"]]
    controls = dict(zip(names, model["start"]["controls"]))
    throttles = [controls[rotor["actuator"]] for rotor in rotors]
    if any(rotor["command"] != "throttle" for rotor in rotors):
        raise Problem("only throttle commands are solved here")
    if any(body["joints"] for body in model["bodies"]):
        raise Problem("the motors must be on a body that does not move")

    rows, rough = (
        solve(run, battery, rotors, throttles, stand["air_density"], step)
        for step in (STEP, 2.0 * STEP)
    )
    # Half the step must give the same: then the step is small enough.
    for fine, coarse in zip(rows, rough):
        for a, b in zip(fine[1:], coarse[1:]):
            if not math.isclose(a, b, rel_tol=1e-9, abs_tol=1e-9):
                raise Problem(f"the step of {STEP} s is too large at {fine[0]} s: {a}, {b}")

    columns = [f"{rotor['name']}.speed" for rotor in rotors] + [f"{battery['name']}.charge"]
    try:
        order = [columns.index(signal) for signal in signals]
    except ValueError as error:
        raise Problem(f"no solution for a signal: {error}") from error
    return [[row[0], *(row[1 + index] for index in order)] for row in rows]
