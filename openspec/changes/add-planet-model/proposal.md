# Proposal

## Why

Long flights, high altitudes and navigation need the shape and rotation of the Earth. JSBSim is used for this, up to orbit.

## What Changes

- Add an ellipsoidal, rotating planet with matching gravity.
- Add the MSIS and Mars atmospheres.
- Add JSBSim's remaining integrators.

## Capabilities

### New Capabilities

- `planet-model`: positions, gravity and motion on a planet

### Modified Capabilities

None.

## Impact

Extends `rustaerial-dynamics` and `rustaerial-flight`. The flat frame stays the default.
