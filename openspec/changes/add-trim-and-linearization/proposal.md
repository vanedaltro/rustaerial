# Proposal

## Why

Control design starts from a steady state and its linear model. For learning, a trimmed start avoids wasting the first seconds of each episode.

## What Changes

- Find steady states for hover, cruise, climb, turn, pull-up and ground.
- Compute linear models with chosen inputs and outputs.
- Sweep over speeds to find the transition corridor of a VTOL.

## Capabilities

### New Capabilities

- `flight-analysis`: trim, linear models and sweeps

### Modified Capabilities

- `command-line`: commands for analysis

## Impact

New crate `rustaerial-analysis`; tools in Python and MCP.
