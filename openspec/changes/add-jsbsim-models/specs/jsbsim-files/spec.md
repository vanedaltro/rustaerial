# Spec Delta

## Purpose

Loads aircraft written for JSBSim.

## ADDED Requirements

### Requirement: Aircraft files
The system SHALL load version 2 `fdm_config` files with the files they refer to, following JSBSim's folder layout.

#### Scenario: All published aircraft
- **WHEN** every aircraft in the pinned JSBSim checkout is loaded
- **THEN** each loads, and elements not yet simulated are listed as warnings

### Requirement: Same flight
Aircraft within the supported features SHALL follow JSBSim's flight.

#### Scenario: Glide
- **WHEN** the c172x, with its engine off and fixed controls, flies for 60 s in both programs
- **THEN** height differs by less than 1 ft and attitude by less than 0.1 degrees

### Requirement: Initial conditions
The system SHALL read both versions of initial-condition files, with all speed, wind and angle forms.

#### Scenario: Calibrated airspeed
- **WHEN** a file gives calibrated airspeed, height and flight-path angle
- **THEN** the starting state matches JSBSim within 1e-6 relative

### Requirement: Conversion
The system SHALL convert a JSBSim aircraft to the rustaerial format.

#### Scenario: Converted aircraft
- **WHEN** an aircraft is converted and flown
- **THEN** the flight equals that of the original file within 1e-9 relative
