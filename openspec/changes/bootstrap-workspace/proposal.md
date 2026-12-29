# Proposal

## Why

The project has no code. Physics written before there is a way to compare it with JSBSim and MuJoCo has to be checked again later.

## What Changes

- Create the Cargo workspace with the crates that 0.1 needs, lints, licence and dependency policy.
- Add one command that runs every check on Linux, macOS and Windows, and run it in CI on Linux and Windows.
- Add a harness that runs JSBSim and MuJoCo as separate programs and compares their results with ours.

## Capabilities

### New Capabilities

- `project-checks`: one command for all checks, and rules for dependencies and origin of code
- `conformance`: comparing results with reference simulators and publishing the outcome

### Modified Capabilities

None.

## Impact

New workspace, `xtask`, CI workflows, `rustaerial-conformance`. JSBSim and MuJoCo become development tools, installed from their Python packages, never linked.
