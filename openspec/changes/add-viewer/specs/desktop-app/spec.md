# Spec Delta

## Purpose

Lets people watch, inspect and fly models.

## ADDED Requirements

### Requirement: Live and recorded flights
The app SHALL show running simulations and recordings, with pause, single steps, speed and a time bar.

#### Scenario: Going back
- **WHEN** a user drags the time bar to an earlier moment
- **THEN** the 3D view and all plots show that moment

### Requirement: Visible physics
The app SHALL show forces, torques, rotor speed, wind, contacts, centre of mass, frames and trails on request.

#### Scenario: Thrust arrows
- **WHEN** the arrows are switched on for a hovering quadcopter
- **THEN** four equal arrows appear at the rotors

### Requirement: Inspection
The app SHALL list all bodies and named values, plot any of them, and allow parameters to be changed.

#### Scenario: Plot
- **WHEN** a user selects a rotor speed and adds it to a plot
- **THEN** the curve follows the simulation

### Requirement: Flying by hand
The app SHALL accept a gamepad or keyboard.

#### Scenario: Gamepad
- **WHEN** a gamepad is connected and rate control is chosen
- **THEN** its sticks fly the drone

### Requirement: Physics unaffected
Drawing SHALL NOT change the results of a simulation.

#### Scenario: Same recording
- **WHEN** a run is repeated with and without the app
- **THEN** the recordings are identical
