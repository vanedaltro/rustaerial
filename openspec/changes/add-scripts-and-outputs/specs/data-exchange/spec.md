# Spec Delta

## Purpose

Sends and receives data while a simulation runs.

## ADDED Requirements

### Requirement: Output formats
The system SHALL write JSBSim's CSV and tabular outputs with its column names and rates.

#### Scenario: Existing tool
- **WHEN** a script that reads JSBSim's CSV is given our file
- **THEN** it works without changes

### Requirement: FlightGear
The system SHALL send FlightGear its flight data.

#### Scenario: External view
- **WHEN** FlightGear waits for data
- **THEN** it shows the simulated aircraft

### Requirement: Input by network
The system SHALL accept JSBSim's text commands by TCP and values by UDP, only when allowed by the user.

#### Scenario: Not allowed
- **WHEN** a file asks for an open port and the user has not allowed it
- **THEN** the port stays closed and a message says how to allow it
