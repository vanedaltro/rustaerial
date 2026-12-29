# Proposal

## Why

Most JSBSim aircraft burn fuel, as do larger drones and hybrid VTOLs. Without this, those files load but do not fly.

## What Changes

- Add piston, turbine, turboprop and rocket engines, and nozzles.
- Add tanks with fuel movement, and mass that follows it.
- Add variable pitch, constant speed and transmissions.

## Capabilities

### New Capabilities

- `fuel-propulsion`: engines, tanks and drive trains

### Modified Capabilities

None.

## Impact

Extends `rustaerial-flight` and the reader.
