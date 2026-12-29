# Design

## Context

JSBSim has a brushless motor and table-based propellers, but its electric engines draw on no battery. MuJoCo has a direct-current motor and no propellers. Learning needs cheap models with parameters that can be varied.

## Goals / Non-Goals

**Goals:**

- Cheap enough that a quadcopter costs little more than a free body.
- Parameters that can be read from a motor and propeller data sheet.

**Non-Goals:**

- Blade-element models, ground effect and wake (`add-vtol-aerodynamics`); fuel engines and variable pitch (`add-engine-library`).

## Decisions

- **Two levels here: constant coefficients, and tables over advance ratio.** The level is chosen in the file. The blade-element level later uses the same element.
- **Motor by speed constant, resistance and no-load current,** the values that manufacturers publish. A first-order lag is available when they are unknown.
- **Rotor speed is a state, integrated implicitly.** Small rotors are stiff at a step of 2 ms and would become unstable otherwise.
- **All rotors on a battery share its voltage.** One battery equation is solved per step.
- **Control value can mean thrust, speed or throttle,** and thrust is the default when a MuJoCo motor is replaced.

## Risks / Trade-offs

- [Tables end before the flight condition does] → values are held at the edge and a flag is raised, so training can detect it.
