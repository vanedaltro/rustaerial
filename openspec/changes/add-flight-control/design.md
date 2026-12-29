# Design

## Context

JSBSim has about 25 components in `flight_control`, `autopilot` and `system`. They run in the order of the file, and each writes a property.

## Goals / Non-Goals

**Goals:**

- Published control systems work unchanged.
- The controllers of the learning environments use the same parts.

**Non-Goals:**

- Replacing PX4 or ArduPilot; a graphical editor for control systems.

## Decisions

- **Components join the same compiled list as functions,** with their memory as part of the saved state.
- **JSBSim's order and numerical methods are kept,** since results depend on both.
- **Failures are inputs of the actuators and sensors,** so learning can vary them.
- **Multirotor parts are new elements** under the aerial block and are marked as extensions. They are not written to JSBSim files.
- **A policy can replace any channel.** Its output is written to the property that the channel would have set.

## Risks / Trade-offs

- [Behaviour at the first step and at reset is subtle] → compared with JSBSim step by step for each component.
