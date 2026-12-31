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

### Requirement: Flying from the keyboard
The app SHALL offer an autopilot that holds a vehicle still in the air or moves it at speeds that keys change by steps, so that no key has to be held or let go. It SHALL show whether the autopilot flies and which speeds it was told. The autopilot SHALL begin only when the user asks for it.

#### Scenario: Fallen drone
- **WHEN** a drone without control values has fallen to the floor and the user presses the key of the autopilot
- **THEN** it takes off and hovers

#### Scenario: Motors that are off
- **WHEN** a model that can fly has all control values at zero and nobody flies it
- **THEN** the app says so, and which key lets it hover

#### Scenario: Vehicle that cannot fly
- **WHEN** the user asks for the autopilot with a vehicle that it cannot fly
- **THEN** the app says why, and nothing else changes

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
