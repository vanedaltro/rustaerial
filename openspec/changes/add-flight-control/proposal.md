# Proposal

## Why

JSBSim lets a file describe the whole control system. VTOL aircraft need this for mixing and transition, and most published aircraft cannot fly without it.

## What Changes

- Implement every JSBSim control component.
- Run channels at their own rates, with JSBSim's order.
- Add ready parts for multirotors: mixer, rate, attitude and position control.

## Capabilities

### New Capabilities

- `flight-control`: control systems described in the model file

### Modified Capabilities

None.

## Impact

Extends `rustaerial-flight`, the reader and the property system.
