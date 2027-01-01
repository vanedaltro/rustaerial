# Spec Delta

## Purpose

Lets vehicles hold, carry and work.

## ADDED Requirements

### Requirement: Constraints and tendons
The system SHALL support connect, weld, joint and tendon equalities, and fixed and spatial tendons.

#### Scenario: Four-bar linkage
- **WHEN** a closed linkage is driven for 10 s
- **THEN** it stays closed within 0.1 mm and agrees with MuJoCo

### Requirement: Grippers
The system SHALL simulate finger and suction grippers.

#### Scenario: Pick and place
- **WHEN** a drone with an arm lifts a 0.2 kg box and places it
- **THEN** the box ends within 2 cm of the target

### Requirement: Slung loads
Loads SHALL hang from ropes that can go slack.

#### Scenario: Pendulum period
- **WHEN** a load swings below a fixed point
- **THEN** its period matches the closed form within 0.5 percent

### Requirement: Attach and release
Bodies SHALL be attachable and releasable in flight. Attaching and releasing SHALL NOT change a position or a velocity by themselves, and momentum SHALL be conserved as well as in MuJoCo with the same model and integrator.

#### Scenario: Dropped load
- **WHEN** a load is released in cruise
- **THEN** the flight that follows is that of a model without the equality, to the last bit
- **AND** with Runge-Kutta 4, total linear and angular momentum before and after agree within 1e-9 relative

#### Scenario: Load taken in flight
- **WHEN** a soft equality takes a load that moves relative to the vehicle
- **THEN** the relative change of the angular momentum is below 1.5e-4 in the reference case, where MuJoCo has 8.8e-5
- **AND** a harder equality makes it smaller
