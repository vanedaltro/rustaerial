# Proposal

## Why

Everything else adds forces to moving bodies. The way state is stored and stepped decides whether thousands of vehicles can run in parallel later, so it comes first.

## What Changes

- Simulate a tree of rigid bodies, from a single free body to a drone with an arm.
- Integrate with a choice of methods, and step without allocating memory.
- Add gravity, the 1976 standard atmosphere, constant wind and MuJoCo's simple fluid forces.
- Run one or many independent copies of a model through the same interface.

## Capabilities

### New Capabilities

- `rigid-body-dynamics`: motion of bodies and joints under forces
- `simulation-stepping`: time steps, state, copies, repeatability
- `standard-atmosphere`: air density, pressure, temperature and constant wind

### Modified Capabilities

None.

## Impact

New crates `rustaerial-dynamics`, `rustaerial-flight` and `rustaerial-sim`; first content of `rustaerial-math` and `rustaerial-model`.
