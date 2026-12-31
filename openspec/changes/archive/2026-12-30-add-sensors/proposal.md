# Proposal

## Why

A policy must learn from what a real drone measures: noisy, delayed and biased signals, not the true state.

## What Changes

- Add inertial, magnetic, pressure, position, range and joint sensors.
- Add noise, bias, drift, delay, sampling rate, range and quantisation to any sensor.
- Read MuJoCo's sensor elements.

## Capabilities

### New Capabilities

- `sensors`: simulated measurements with realistic errors

### Modified Capabilities

None.

## Impact

Extends `rustaerial-flight`, the reader and the aerial block.
