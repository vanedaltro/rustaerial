# Design

## Context

JSBSim has a brushless motor and table-based propellers, but its electric engines draw on no battery. MuJoCo has a direct-current motor and no propellers. Learning needs cheap models with parameters that can be varied.

## Goals / Non-Goals

**Goals:**

- Cheap enough for learning: the 5 million steps per second that `ROADMAP.md` asks of a quadcopter.
- Parameters that can be read from a motor and propeller data sheet.

**Non-Goals:**

- Blade-element models, ground effect and wake (`add-vtol-aerodynamics`); fuel engines and variable pitch (`add-engine-library`).

## Decisions

- **Two levels here: constant coefficients, and tables over advance ratio.** The level is chosen in the file. The blade-element level later uses the same element.
- **Motor by speed constant, resistance and no-load current,** the values that manufacturers publish. A first-order lag is available when they are unknown.
- **Rotor speed is a state, integrated implicitly.** Small rotors are stiff at a step of 2 ms and would become unstable otherwise.
- **All rotors on a battery share its voltage.** One battery equation is solved per step.
- **Control value can mean thrust, speed or throttle,** and thrust is the default when a MuJoCo motor is replaced.

### Axes, signs and the air

- **Thrust axis.** A rotor that replaces a MuJoCo motor sits at the site of that motor and pushes along the force part of its `gear`. A rotor with its own place pushes along its z axis.
- **Spin.** Counterclockwise is the right-hand rule about the thrust axis. The air turns the body the other way: a clockwise rotor turns it counterclockwise.
- **Advance ratio** is `J = V / (n D)`, with `V` the speed of the hub through the air along the thrust axis. Flow across the axis has no effect.
- **At zero speed** a rotor has no load, whatever the wind. **In reverse flow** `J` is below zero; a table that starts at zero holds its first value there and the step is counted. **In vacuum** there is no load, and a thrust command asks for speed zero.
- **Outside a table** the edge value holds, and `steps_outside` of that rotor and copy grows by one for each step. The caller may set it back to zero. Constant coefficients are never outside.
- **`air_density`** is an option of its own, 1.225 kg/m3 by default. The `density` of MuJoCo is 0 by default and drives only its simple fluid forces.

### What a control value means

The command of a rotor is the force that its MuJoCo actuator would have, before the gear: after control range, activation, gain and bias, and force range. The actuator itself then pushes nothing.

- **Thrust (default).** The rotor aims for the speed `n = sqrt(T / (rho D^4 CT(0)))`, where `T` is the command times the length of the force part of the gear. So the steady thrust in still air equals that of the MuJoCo motor. It is not corrected for airspeed, as a real speed controller does not know it.
- **Reaction torque comes from the propeller, not from the gear.** Its size for each newton is `D CP / (2 pi CT)`. For `examples/quadrotor.xml` this is 0.01563 m, against 0.016 in the gear: 2.3 % less yaw torque than in MuJoCo. Taking the size from the gear instead would contradict the motor, whose current follows from the same torque. The sign follows from the spin, and a gear with the opposite sign is an error. `RotorSpec::torque_per_thrust` lets a reader warn when the sizes differ.
- **Speed** is in rad/s, **throttle** is the share of the battery voltage from 0 to 1.
- A command below zero means zero: rotors do not reverse.
- A rotor stands still in a new state, so a drone sinks until its rotors have spun up. `settle_rotors` puts them at the speed that their controls hold.

### Motor and battery

- `v = R i + k w` and `torque = k (i - i0)`, with the current between zero and its limit. The motor does not brake. The speed controller is ideal: it reaches its target as fast as voltage and current allow.
- The controller takes from the battery the power that it gives to the motor, so the battery current is the throttle times the motor current.
- Open voltage falls linearly with charge from the full to the empty value and is zero once the battery is empty. The step in which it becomes empty may take slightly more than the capacity, so that charge always equals the sum of the reported current.
- The lag model approaches its target exactly exponentially and uses no battery.
- **The voltage equation** `v + R I(v) = open voltage` can have two solutions, because a rotor that keeps its speed takes a constant power, so less current at a higher voltage. The higher one counts. At most one solution is above half of the open voltage, since the battery gives less power there the higher its voltage is, and rotors take more or the same. The search begins at the voltage of the last step if that one and the result are above half, else at the open voltage. So the last step does not decide which solution is found. Only a table that jumps up and down can break this rule: in random tests with such tables, about 1 step in 10,000 did.
- Newton steps are kept in a bracket and replaced by halving when they do not shrink, because the current has kinks at its limits, where plain Newton steps can alternate forever.
- **Full throttle is not always the most.** A very weak battery gives most power at half of its open voltage. Rotors that spin up at full throttle can pull it below that and stay slower than their command, although the battery could keep them at it. `settle_rotors` then gives the commanded speed. Usual batteries are far from this: it takes about 1 ohm for the example.
- **Air that drives a rotor** (a power coefficient below zero) allows several steady speeds. A step and `settle_rotors` take the first one that the rotor comes to from its present speed.

### Rotors in a time step

Once per step, before all other forces, backward Euler gives the speeds at the end of the step, with the airspeed at its start. Within the step a speed changes linearly. The spin-up torque on the body is then exactly the momentum that the rotor gains, whatever the integrator.

| Integrator | Speed used for thrust and gyroscopic torque | Angular momentum without air |
| --- | --- | --- |
| Euler | at the start of the step | exact for a vehicle without total momentum or turning about a principal rotor axis; else first order |
| Implicit | at the start; gyroscopic torque at the end for a free body without joints, plus damping of thrust by airspeed | the same, with half the error for a free body |
| Runge-Kutta 4 | at each stage | 1e-8 also for a tumbling vehicle (measured: 3e-11) |

- The rotor speed itself is first order in time with all three.
- Explicit Euler lets fast gyroscopic nutation grow slowly, as it does for bodies without rotors. A vehicle with heavy rotors should use another integrator.
- The body inertia must include the rotors as if they stood still. The effect of the angular acceleration of the body on the rotor speed is neglected, which is about the ratio of the two inertias.

### Failures and drag

- **Effectiveness** goes from 1 to 0 for each rotor and copy. The vehicle feels that share of thrust, torque and battery current; the speed goes on as for a healthy rotor. A motor that is only no longer driven is a command of zero.
- **Drag areas** give `-rho/2 |v| (CdA * v)` along the body axes at the centre of mass, with `v` relative to the wind, and no torque. They replace the simple fluid forces of MuJoCo on that body, so that drag does not count twice.

### Cost

- **A quadcopter costs several times a free body.** The first goal was that it costs little more. That was not possible: each of its rotors needs a command, the balance of its motor with a shared battery, and the forces of its propeller. `docs/benchmarks.md` has the numbers.
- **Once per step instead of once per calculation of the forces.** The command of a rotor counts for the whole step, so Runge-Kutta 4 computes it once. What a motor needs is prepared once, and the search for the voltage of the battery only repeats what depends on it.
- **Models without rotors** take as long for a step as before, measured by turns against the code before this change. Only each call costs a little more, because two more lists of each copy are looked at: 1 to 3 ns (1 to 2 %) for each step of a free body in a batch with 10 steps in a call, and nothing measurable with 200 steps in a call.

## Risks / Trade-offs

- [Tables end before the flight condition does] → values are held at the edge and a flag is raised, so training can detect it.
