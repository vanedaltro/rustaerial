# Spec Delta

## Purpose

Simulates flight around a turning planet.

## ADDED Requirements

### Requirement: Ellipsoidal planet
The system SHALL support WGS84 position, height and gravity with J2, and planet rotation.

#### Scenario: NASA check cases
- **WHEN** the published atmospheric check cases are flown
- **THEN** results lie within the spread of the published simulators

### Requirement: Other planets
Size, shape, rotation and gravity SHALL be settable.

#### Scenario: Moon
- **WHEN** a body falls on the Moon
- **THEN** its acceleration matches the given constant

### Requirement: Upper atmosphere
The system SHALL provide the MSIS and Mars atmospheres.

#### Scenario: MSIS values
- **WHEN** density is computed for the published test inputs
- **THEN** it agrees within 1 percent

### Requirement: Orbit
Orbits SHALL keep their energy.

#### Scenario: One day
- **WHEN** JSBSim's `ball` orbits for 24 h in both programs
- **THEN** positions agree within 100 m

### Requirement: Agreement with the flat frame
Short flights SHALL agree in both frames when rotation is off.

#### Scenario: Short flight
- **WHEN** a drone flies for 60 s within 200 m
- **THEN** its positions agree within 1 cm
