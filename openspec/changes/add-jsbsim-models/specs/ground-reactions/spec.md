# Spec Delta

## Purpose

Supports aircraft on their landing gear.

## ADDED Requirements

### Requirement: Landing gear
The system SHALL simulate wheel and structural contact points with springs, damping, rebound, friction, steering, brakes and retraction.

#### Scenario: Standing aircraft
- **WHEN** the c172x stands on the ground for 60 s in both programs
- **THEN** the settled height and pitch agree within 1 percent, and it does not creep

### Requirement: External forces
Files SHALL be able to define forces and moments in body, local or wind axes, controlled by properties.

#### Scenario: Parachute
- **WHEN** a force in wind axes is switched on
- **THEN** the body slows down along its path
