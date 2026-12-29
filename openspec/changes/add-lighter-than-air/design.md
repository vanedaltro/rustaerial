# Design

## Context

JSBSim ships an airship, a blimp and a weather balloon that use gas cells. For a light body, the air it pushes along matters as much as its own mass.

## Goals / Non-Goals

**Goals:**

- The three published models fly.

**Non-Goals:**

- Shape changes of soft hulls.

## Decisions

- **Gas as an ideal gas with one temperature per cell,** with heat flow given by functions in the file.
- **Added mass is a matrix added to the inertia of the body,** given in the file or drafted from an ellipsoid. Added explicitly as a force, it would be unstable for light bodies.

## Risks / Trade-offs

- [Pressure valves are stiff] → solved implicitly.
