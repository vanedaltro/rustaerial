# Design

## Context

JSBSim has inertial and magnetic sensors with simple noise. MuJoCo has many sensors and leaves noise to the user. Autopilots under test need barometer, GPS and magnetometer as well.

## Goals / Non-Goals

**Goals:**

- Noise given in the units of data sheets.
- Repeatable errors for each copy.

**Non-Goals:**

- Camera images, which `add-viewer` provides; realistic pictures.

## Decisions

- **Every sensor is a true value followed by the same chain of errors:** scale and misalignment, bias, noise, drift, range, steps, delay. One implementation serves all.
- **Noise density and bias instability are inputs,** converted to the sampling rate. A plain standard deviation is accepted too.
- **MuJoCo sensors keep their order in the output,** and an aerial element adds errors to a sensor by name.
- **Range finders use the collision shapes,** so there is one description of the world.

## Risks / Trade-offs

- [Delays need a history for each copy] → a ring of fixed length, sized from the model.
