# Proposal

## Why

Most vehicles exist first in CAD. Measuring mass, inertia and rotor positions by hand is slow and a common source of errors.

## What Changes

- Read STL, OBJ, glTF and STEP.
- Compute mass, centre of mass and inertia from shapes and materials.
- Make simple collision shapes from detailed meshes.
- Guide the user to mark rotors, hinges and sensors, and write a model file.
- Draft drag areas from the shape.

## Capabilities

### New Capabilities

- `cad-import`: models from CAD files

### Modified Capabilities

- `desktop-app`: a guided import

## Impact

New crate `rustaerial-cad`; adds `rustaerial import`.
