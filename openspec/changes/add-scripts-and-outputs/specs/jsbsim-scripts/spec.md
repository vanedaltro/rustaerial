# Spec Delta

## Purpose

Runs scripted flights.

## ADDED Requirements

### Requirement: Scripts
The system SHALL run JSBSim scripts with conditions, delays, repeated events, steps, ramps, exponential changes, functions and notifications.

#### Scenario: Published scripts
- **WHEN** every script in the pinned JSBSim checkout is run in both programs
- **THEN** each finishes, and the report lists the largest difference for height, speed and attitude

### Requirement: Compatible command
The program SHALL accept JSBSim's command-line options.

#### Scenario: Known call
- **WHEN** an existing JSBSim call with script, root folder and end time is repeated with `rustaerial jsbsim`
- **THEN** it runs with the same meaning
