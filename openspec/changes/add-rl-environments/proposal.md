# Proposal

## Why

This is the main purpose of the project. An engine becomes useful for learning only with observations, rewards, resets, randomisation and a Python package that existing libraries accept.

## What Changes

- Step batches of environments on all CPU cores, with automatic reset.
- Provide tasks for hover, tracking, racing through gates, landing and failures.
- Vary parameters, wind, delays and starting states for each copy.
- Publish a Python package for Gymnasium and PettingZoo with arrays shared without copying.

## Capabilities

### New Capabilities

- `learning-environments`: observations, actions, rewards, resets, tasks and randomisation
- `python-package`: use from Python

### Modified Capabilities

None.

## Impact

New crates `rustaerial-env` and `rustaerial-python`; wheels for three platforms.
