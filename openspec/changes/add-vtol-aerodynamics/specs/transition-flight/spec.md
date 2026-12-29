# Spec Delta

## Purpose

Covers complete vehicles between hover and cruise.

## ADDED Requirements

### Requirement: Reference vehicles
The system SHALL include a quadplane, a tilt-rotor, a tail-sitter and a helicopter, with the source of their data.

#### Scenario: Transition
- **WHEN** each vehicle flies from hover to cruise and back with its example controller
- **THEN** height stays within 5 m of the target

### Requirement: Tilting parts
Rotors and wings SHALL be able to tilt during flight, with their reaction on the vehicle.

#### Scenario: Quick tilt
- **WHEN** rotors tilt by 90 degrees in 1 s
- **THEN** the gyroscopic and reaction moments act on the body

### Requirement: Transition task
The learning tasks SHALL include transition.

#### Scenario: Learned transition
- **WHEN** PPO trains the quadplane task with the published settings
- **THEN** at least 90 percent of 1,000 test episodes finish both transitions without ground contact
