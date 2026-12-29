# Proposal

## Why

Drones that grasp, carry and work together are the clearest reason to join flight dynamics with a robotics engine.

## What Changes

- Add equality constraints and tendons.
- Add the remaining useful actuators, including suction.
- Add attaching and releasing during flight.
- Provide tasks for grasping, slung loads and formations.

## Capabilities

### New Capabilities

- `aerial-manipulation`: constraints, tendons, grippers and loads

### Modified Capabilities

- `learning-environments`: tasks for manipulation and swarms

## Impact

Extends `rustaerial-dynamics`, the reader and `docs/mjcf-support.md`.
