# Proposal

## Why

Training often runs on servers without a desktop. A terminal app shows flights and training there, over a plain remote connection.

## What Changes

- Add `rustaerial tui`, built with Termite.
- Show the model tree, values, plots, contacts and a simple 3D view.
- Watch many environments, and control a simulation from the keyboard.

## Capabilities

### New Capabilities

- `terminal-app`: the terminal program

### Modified Capabilities

None.

## Impact

Extends `rustaerial-cli` with `termite-tui`.
