# Spec Delta

## Purpose

Computes aerodynamic forces from the data in the file.

## ADDED Requirements

### Requirement: Functions
The system SHALL support all function operations listed in `docs/jsbsim-parity.md`, with JSBSim's results.

#### Scenario: Every operation
- **WHEN** each operation is evaluated at 1,000 random inputs
- **THEN** results match JSBSim within 1e-12 relative, except for random operations, which match in distribution

### Requirement: Tables
The system SHALL support tables of one, two and three dimensions, internal or shared.

#### Scenario: Outside the table
- **WHEN** an input lies beyond the last row
- **THEN** the value at the edge is used

### Requirement: Axis systems
Forces SHALL be accepted in wind, body, axial-normal and stability axes, and moments in body, stability and wind axes.

#### Scenario: Mixed systems
- **WHEN** a file mixes systems that do not go together
- **THEN** loading fails with the reason

### Requirement: On any body
Aerodynamic elements SHALL be usable on any body of a MuJoCo model.

#### Scenario: Winged drone
- **WHEN** a wing table acts on a body of a quadcopter
- **THEN** its lift acts at the reference point of that body
