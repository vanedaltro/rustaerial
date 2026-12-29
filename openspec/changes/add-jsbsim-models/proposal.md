# Proposal

## Why

JSBSim's format holds decades of aircraft models and the knowledge of how to describe one. Reading it gives rustaerial winged flight and a strict reference at the same time.

## What Changes

- Read `fdm_config` files with their engine, system and initial-condition files.
- Implement properties, functions and tables.
- Implement aerodynamic build-up, mass balance, ground reactions and external reactions.
- Allow the same elements inside the aerial block, on any body.

## Capabilities

### New Capabilities

- `jsbsim-files`: reading JSBSim aircraft
- `property-system`: named values with JSBSim's names and units
- `aerodynamic-buildup`: forces and moments from functions and tables
- `ground-reactions`: landing gear on springs

### Modified Capabilities

None.

## Impact

Extends `rustaerial-format`, `rustaerial-model` and `rustaerial-flight`.
