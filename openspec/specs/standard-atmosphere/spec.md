# standard-atmosphere Specification

## Purpose
Provides the pressure, temperature and density of the air that vehicles move through.

## Requirements

### Requirement: Standard atmosphere
The system SHALL compute temperature, pressure, density, speed of sound and viscosity by the 1976 US Standard Atmosphere up to 86 km geometric altitude.

#### Scenario: Published table
- **WHEN** values are computed at the altitudes of the published table
- **THEN** they agree within 0.1 percent

### Requirement: Air-relative motion
Aerodynamic quantities SHALL use the velocity relative to the moving air.

#### Scenario: Drifting with the wind
- **WHEN** a body moves with the same velocity as the wind
- **THEN** its airspeed is zero and no drag acts

### Requirement: Simple fluid forces
Bodies without aerial elements SHALL receive MuJoCo's inertia-box or ellipsoid fluid forces when density or viscosity is set.

#### Scenario: Falling box
- **WHEN** a box falls through air for 5 s
- **THEN** its velocity matches MuJoCo within 1e-6 m/s
