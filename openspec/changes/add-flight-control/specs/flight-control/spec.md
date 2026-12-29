# Spec Delta

## Purpose

Runs control systems given in the model.

## ADDED Requirements

### Requirement: All components
The system SHALL support the control components listed in `docs/jsbsim-parity.md`.

#### Scenario: Component tests
- **WHEN** each component receives steps, ramps and random signals in both programs
- **THEN** outputs agree within 1e-9 relative at every step

### Requirement: Channels
Channels SHALL run in the order of the file, at their own rate, and SHALL be switchable.

#### Scenario: Slow channel
- **WHEN** a channel runs at a quarter of the simulation rate
- **THEN** its outputs change at every fourth step

### Requirement: Actuator limits and failures
Actuators SHALL support lag, rate limits, hysteresis, bias and limits, and failures to zero, to hard-over and stuck.

#### Scenario: Stuck elevator
- **WHEN** an elevator gets stuck in flight
- **THEN** its position stays constant whatever the command

### Requirement: Wind-up
Integrators SHALL stop while their trigger property is on.

#### Scenario: Saturated actuator
- **WHEN** an actuator stays at its limit for 5 s
- **THEN** the integrator does not grow in that time

### Requirement: Multirotor parts
The system SHALL provide a mixer computed from the rotor positions, and rate, attitude and position controllers.

#### Scenario: Six rotors
- **WHEN** a mixer is requested for a hexacopter without further data
- **THEN** roll, pitch, yaw and thrust commands each produce only their own effect within 1 percent

### Requirement: Replaceable channels
An outside command SHALL be able to replace the output of a channel.

#### Scenario: Policy as pitch control
- **WHEN** a policy replaces the pitch channel
- **THEN** all other channels continue
