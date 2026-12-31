# Proposal

## Why

It makes the first release usable without writing Rust. It is also where the shared session layer starts, which the terminal app, desktop app and MCP server need.

## What Changes

- Add the `rustaerial` program with commands to check, run, convert, inspect and benchmark models.
- Record results to CSV and Parquet.
- Add a session layer that holds every operation, so all interfaces share it.

## Capabilities

### New Capabilities

- `command-line`: the `rustaerial` program
- `sessions`: loading, running, inspecting and recording, shared by all interfaces

### Modified Capabilities

None.

## Impact

New crates `rustaerial-session`, `rustaerial-cli` and `rustaerial`.
