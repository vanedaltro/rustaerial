# command-line Specification

## Purpose
Gives access to the simulator from a terminal and from scripts.

## Requirements

### Requirement: Core commands
The program SHALL check, run, convert, inspect and benchmark a model.

#### Scenario: First flight
- **WHEN** a user runs the example quadcopter for 5 s with constant controls
- **THEN** the program reports the final state and writes a recording

### Requirement: Machine-readable output
Every command SHALL offer JSON output, and SHALL use exit codes that separate success, a bad model and a failed simulation.

#### Scenario: Script use
- **WHEN** a model with an error is checked with JSON output
- **THEN** standard output is valid JSON with file, line and message, and the exit code is not zero

### Requirement: Overrides
The user SHALL be able to set parameters, starting state, step, duration and seed from the command line.

#### Scenario: Changed mass
- **WHEN** a run sets the chassis mass to 1.5 kg
- **THEN** the simulation uses it and the file is not changed
