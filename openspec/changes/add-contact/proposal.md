# Proposal

## Why

A drone that learns must be able to crash, land and perch. JSBSim has only points on springs, and contact is the main reason people choose MuJoCo.

## What Changes

- Detect collisions between simple shapes, convex meshes, planes and height fields.
- Solve contact with friction, using MuJoCo's parameters and meaning.
- Add joint limits and friction loss, which use the same solver.
- Report contacts, so that tasks can react to them.

## Capabilities

### New Capabilities

- `contact-dynamics`: collision detection and contact forces

### Modified Capabilities

- `simulation-stepping`: contact adds a stage and solver options

## Impact

Extends `rustaerial-dynamics`, the reader and `docs/mjcf-support.md`.
