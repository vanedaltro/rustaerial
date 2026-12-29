# Spec Delta

## Purpose

Finds steady flight and describes small motions around it.

## ADDED Requirements

### Requirement: Trim
The system SHALL find controls and attitude for a requested steady state, within limits.

#### Scenario: Glide
- **WHEN** the c172x, with its engine off, is trimmed for a steady glide at 80 knots in both programs
- **THEN** angle of attack, elevator and glide angle agree within 1 percent of their range

#### Scenario: Hover
- **WHEN** the example quadcopter is trimmed for hover
- **THEN** accelerations are below 1e-8 in SI units

### Requirement: Impossible trim
The system SHALL say which limit prevents a steady state.

#### Scenario: Too slow
- **WHEN** level flight is requested below stall speed
- **THEN** the answer names the limiting quantity and gives the nearest result

### Requirement: Choice between solutions
With more controls than needed, the system SHALL choose by a stated preference.

#### Scenario: Tilt-rotor
- **WHEN** a tilt-rotor is trimmed at half its transition speed with least power
- **THEN** the tilt angle found needs no more power than any neighbouring angle

### Requirement: Linear models
The system SHALL compute state-space matrices with names and units.

#### Scenario: Known modes
- **WHEN** the c172x is linearised in a steady glide in both programs
- **THEN** the eigenvalues agree within 1 percent

### Requirement: Sweeps
The system SHALL repeat analyses over a grid and mark where no steady state exists.

#### Scenario: Transition corridor
- **WHEN** a quadplane is swept over speed and attitude
- **THEN** the result shows the region of possible steady flight
