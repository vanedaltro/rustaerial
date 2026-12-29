# Proposal

## Why

A drone trained with ideal thrust often fails in reality, because motors take time, batteries sag and propellers lose thrust in forward flight.

## What Changes

- Model propellers by coefficients or tables over advance ratio, and motors by their electrical constants.
- Model a battery with voltage sag and charge.
- Include spin-up, reaction torque and gyroscopic torque.
- Add drag for bodies without an aerodynamic model.

## Capabilities

### New Capabilities

- `rotor-propulsion`: electric motors, batteries, propellers and simple drag

### Modified Capabilities

None.

## Impact

Extends `rustaerial-flight` and the aerial block. After it, the example quadcopter flies.
