# Proposal

## Why

This is what neither JSBSim nor MuJoCo gives ready-made. During transition, wings are stalled, rotors blow over them, and rotors meet air from the side.

## What Changes

- Model wings by strips over the full circle of angles.
- Add a blade-element rotor model with inflow, usable from hover to forward flight.
- Add ground effect, descent into the own wake, rotor wash on wings, and overlap of rotors.
- Provide reference vehicles: quadplane, tilt-rotor, tail-sitter and a helicopter.

## Capabilities

### New Capabilities

- `wing-aerodynamics`: wings by strips, with control surfaces
- `rotor-aerodynamics`: rotors in any flow
- `transition-flight`: complete vehicles from hover to cruise and back

### Modified Capabilities

- `cad-import`: wings and control surfaces

## Impact

Extends `rustaerial-flight`, the aerial block, CAD drafts and learning tasks.
