# Proposal

## Why

The same firmware that flies the real drone can be tested here first. For learning, it is also the way to compare a policy with a proven controller.

## What Changes

- Connect ArduPilot by its JSON interface and PX4 by MAVLink.
- Step together with the autopilot, faster than real time where possible.
- Add settings for a quadcopter, a plane and a quadplane.

## Capabilities

### New Capabilities

- `autopilot-bridges`: simulated vehicles flown by PX4 and ArduPilot

### Modified Capabilities

None.

## Impact

New crate `rustaerial-bridge`; adds a command to run with an autopilot.
