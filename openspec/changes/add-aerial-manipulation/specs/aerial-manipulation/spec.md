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
Bodies SHALL be attachable and releasable in flight, with momentum conserved.

#### Scenario: Dropped load
- **WHEN** a load is released in cruise
- **THEN** total momentum before and after agrees within 1e-9 relative
