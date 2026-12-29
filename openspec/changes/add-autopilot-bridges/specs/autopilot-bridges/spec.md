# Spec Delta

## Purpose

Connects autopilots to simulated vehicles.

## ADDED Requirements

### Requirement: ArduPilot
The system SHALL exchange motor and state data with ArduPilot's JSON interface, with 16 or 32 channels.

#### Scenario: Copter mission
- **WHEN** the named ArduPilot release flies a square with the example quadcopter
- **THEN** every waypoint is reached within 1 m

#### Scenario: Restarted autopilot
- **WHEN** the autopilot restarts and its frame counter begins again
- **THEN** the simulation resets and continues

### Requirement: PX4
The system SHALL exchange sensor and actuator messages with PX4.

#### Scenario: Hover
- **WHEN** the named PX4 release takes off with the example quadcopter
- **THEN** it holds 5 m of height within 0.3 m

### Requirement: Lockstep
The simulation and the autopilot SHALL advance together, and a pause of one SHALL pause the other.

#### Scenario: Slow computer
- **WHEN** the simulation is slowed to a tenth of its speed
- **THEN** the flight has the same path within the noise of the autopilot

### Requirement: VTOL
A quadplane SHALL fly transitions under at least one autopilot.

#### Scenario: Automatic transition
- **WHEN** a mission contains both transitions
- **THEN** it is completed without help

### Requirement: Lost connection
A missing autopilot SHALL be reported and SHALL NOT block the program.

#### Scenario: Autopilot stops
- **WHEN** the autopilot ends during a flight
- **THEN** the simulation pauses and says so within 2 s
