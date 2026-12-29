# Proposal

## Why

Wind is the main disturbance for small aircraft. A policy trained in calm air fails outdoors.

## What Changes

- Add steady wind with height, gusts, turbulence and downbursts.
- Add wind fields that vary in space, also from files.
- Add atmosphere offsets and humidity.

## Capabilities

### New Capabilities

- `wind`: moving air

### Modified Capabilities

- `standard-atmosphere`: offsets, gradients and humidity

## Impact

Extends `rustaerial-flight` and the randomisation of learning tasks.
