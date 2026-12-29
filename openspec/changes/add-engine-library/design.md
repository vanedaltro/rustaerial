# Design

## Context

JSBSim models engines by a few physical relations with many parameters and phases such as starting, stall and fire. The public documentation describes the parameters. The equations come from the literature first, and from notes made while reading the source where the literature is silent.

## Goals / Non-Goals

**Goals:**

- All engine files published with JSBSim run.

**Non-Goals:**

- Combustion chemistry; engine parts beyond those in JSBSim's files.

## Decisions

- **Each engine is a small state machine with continuous states,** kept in the saved state.
- **Engines and thrusters are separate,** as in JSBSim, so an electric motor can drive a variable-pitch propeller.
- **A transmission links several engines and rotors by one speed equation.** This also covers hybrid drives.
- **Tank mass changes the body through the moving-mass interface** of `add-flight-core`.

## Risks / Trade-offs

- [Relations are not written down anywhere except in JSBSim's source] → read them there, describe them in a note, implement from the note, and compare the results.
