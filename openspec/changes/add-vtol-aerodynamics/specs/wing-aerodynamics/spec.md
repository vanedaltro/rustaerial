# Spec Delta

## Purpose

Computes the forces on wings and control surfaces.

## ADDED Requirements

### Requirement: All angles
Wings SHALL give finite and continuous forces for every angle of attack and sideslip.

#### Scenario: Full turn
- **WHEN** a wing is turned through 360 degrees
- **THEN** forces have no jumps, and lift is close to zero at 90 degrees

### Requirement: Wing shape
Wings SHALL be described by section, span, chord, twist, sweep and dihedral.

#### Scenario: Published wing
- **WHEN** a rectangular wing with published wind-tunnel data is simulated below stall
- **THEN** the lift slope agrees within 5 percent

### Requirement: Control surfaces
Surfaces SHALL change the forces of the strips they cover, and a joint or a control value SHALL move them.

#### Scenario: Ailerons
- **WHEN** the ailerons move in opposite directions
- **THEN** a rolling moment with the right sign and adverse yaw appear
