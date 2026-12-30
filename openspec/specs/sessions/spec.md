# sessions Specification

## Purpose
Holds the operations that every interface offers, from loading a model to recording a flight.

## Requirements

### Requirement: Shared operations
The command line, terminal app, desktop app and MCP server SHALL use the same operations for loading, running, pausing, stepping, resetting, reading and changing values.

#### Scenario: Same result everywhere
- **WHEN** the same run is started from two interfaces
- **THEN** the recordings are identical

### Requirement: Named values
Every state, input and parameter SHALL have a path, a unit and a description, and SHALL be searchable.

#### Scenario: Search
- **WHEN** a user searches for "battery"
- **THEN** all battery values are listed with units

### Requirement: Recording
The system SHALL record chosen values at a chosen rate to CSV or Parquet.

#### Scenario: Recording rate
- **WHEN** values are recorded at 100 Hz from a simulation at 500 Hz
- **THEN** the file has one row every 10 ms, with exact times

### Requirement: Speed control
A run SHALL go as fast as possible, or at a multiple of real time.

#### Scenario: Real time
- **WHEN** a 10 s flight runs in real time on an idle machine
- **THEN** it takes 10 s within 1 percent
