# Spec Delta

## Purpose

Describes how the air moves.

## ADDED Requirements

### Requirement: Steady wind
Wind SHALL be given by speed and direction, or by components, with an optional change with height.

#### Scenario: Wind with height
- **WHEN** a logarithmic profile is given with 5 m/s at 10 m
- **THEN** the wind at 2 m follows the closed form

### Requirement: Gusts
The system SHALL support 1-cosine gusts with duration, strength, direction and axes.

#### Scenario: Same gust
- **WHEN** a gust from a JSBSim script is used in both programs
- **THEN** the wind agrees within 1e-9 relative

### Requirement: Turbulence
The system SHALL provide Dryden and von Kármán turbulence and JSBSim's other models.

#### Scenario: Spectrum
- **WHEN** 1,000 s of turbulence are recorded at constant airspeed
- **THEN** strength is within 5 percent of the specification, and the spectrum follows it over two decades

#### Scenario: Hover
- **WHEN** a drone hovers in turbulence at zero airspeed and 5 m/s of wind
- **THEN** the turbulence stays finite and varies with time

### Requirement: Downbursts
The system SHALL support downbursts with position, size and strength.

#### Scenario: Crossing
- **WHEN** an aircraft crosses a downburst
- **THEN** it meets headwind, then downwind, then tailwind

### Requirement: Wind fields
Wind SHALL be able to differ between parts of a vehicle and to come from a file.

#### Scenario: Edge of a jet
- **WHEN** only the left rotors are in a stream of air
- **THEN** the vehicle receives a rolling moment
