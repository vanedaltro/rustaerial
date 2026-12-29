# Spec Delta

## Purpose

Shows and controls simulations in a terminal.

## ADDED Requirements

### Requirement: Flight view
The app SHALL show attitude, position, rotor speeds, battery and chosen plots of a running or recorded flight.

#### Scenario: Small terminal
- **WHEN** the app runs in 80 by 24 characters
- **THEN** attitude, height, rotor speeds and one plot are visible

### Requirement: Control
The user SHALL be able to run, pause, step, reset, change values and choose the speed from the keyboard.

#### Scenario: Changed wind
- **WHEN** the user pauses, sets a wind of 5 m/s and continues
- **THEN** the simulation uses the new wind

### Requirement: 3D in a terminal
The app SHALL show the scene as an image if the terminal supports it, and otherwise as lines.

#### Scenario: Plain terminal
- **WHEN** the terminal cannot show images
- **THEN** the vehicle and floor appear as lines

### Requirement: Training view
The app SHALL attach to a running training on the same machine and show speed, returns, episode lengths and one chosen environment.

#### Scenario: Detached
- **WHEN** the app is closed during a training
- **THEN** the training continues

### Requirement: Restored terminal
The app SHALL restore the terminal when it ends, also after an error.

#### Scenario: Failure
- **WHEN** the simulation fails while the app is open
- **THEN** the terminal is usable and shows the error
