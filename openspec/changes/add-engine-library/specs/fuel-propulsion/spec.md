# Spec Delta

## Purpose

Produces thrust and power from fuel.

## ADDED Requirements

### Requirement: Engine types
The system SHALL simulate piston, turbine, turboprop and rocket engines from JSBSim's engine files.

#### Scenario: Published engines
- **WHEN** every published engine file runs through start, idle, full power and stop in both programs
- **THEN** thrust or power and fuel flow agree within 2 percent in steady states

### Requirement: Phases and failures
Engines SHALL support starting, stopping, running dry, stall, seizure and fire where JSBSim does.

#### Scenario: Out of fuel
- **WHEN** the only tank runs empty in flight
- **THEN** the engine stops, and starts again after refuelling

### Requirement: Tanks
Fuel SHALL be taken by priority, moved, dumped and refilled, and its mass SHALL move the centre of mass.

#### Scenario: Uneven fuel
- **WHEN** the left tank is emptied first
- **THEN** the centre of mass moves right by the calculated distance

### Requirement: Variable pitch
Propellers SHALL support manual pitch, constant speed, feathering and reverse.

#### Scenario: Constant speed
- **WHEN** airspeed rises with a constant-speed propeller
- **THEN** its speed stays within 1 percent

### Requirement: Transmissions
Several engines and rotors SHALL be linkable with clutch, brake and free wheel.

#### Scenario: Engine failure
- **WHEN** the engine of a helicopter stops
- **THEN** the free wheel lets the rotor continue to turn
