# Proposal

## Why

JSBSim users have scripts, recordings and connected programs. With these, they can switch without rewriting them.

## What Changes

- Run JSBSim scripts with events.
- Write its output formats, and connect to FlightGear.
- Accept values by TCP and UDP.
- Review every row of the parity table.

## Capabilities

### New Capabilities

- `jsbsim-scripts`: scripted runs with events
- `data-exchange`: outputs and connections to other programs

### Modified Capabilities

None.

## Impact

Extends the session layer, `rustaerial-bridge` and the command line.
