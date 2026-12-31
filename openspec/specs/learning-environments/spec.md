# learning-environments Specification

## Purpose
Turns models of vehicles into tasks that a policy can learn on many copies at once.

## Requirements

### Requirement: Batched steps
The system SHALL step many environments with one call, using all requested cores, and SHALL reset finished ones by itself.

#### Scenario: Finished environment
- **WHEN** one environment ends within a batch
- **THEN** the call returns its last observation, the reason, and the first observation of the next episode

### Requirement: Action levels
An environment SHALL accept commands for motors, thrust with body rates, attitude, velocity or position.

#### Scenario: Rate commands
- **WHEN** a constant roll rate is commanded
- **THEN** the drone reaches it within 5 percent in 0.2 s

### Requirement: Ready tasks
The system SHALL include hover, trajectory tracking, gate racing, landing and motor failure.

#### Scenario: Learned hover
- **WHEN** a standard PPO implementation trains the hover task with the published settings
- **THEN** with each of three seeds, the policy stays within 0.1 m of the target in at least 95 percent of 1,000 test episodes

### Requirement: Randomisation
Mass, inertia, motor, battery, aerodynamic, sensor, delay, wind and starting values SHALL be variable per episode from given distributions.

#### Scenario: Repeatable variation
- **WHEN** a batch is reset twice with one seed
- **THEN** all drawn values are identical

### Requirement: Several vehicles
One environment SHALL hold several vehicles that can collide.

#### Scenario: Two drones
- **WHEN** two drones of one environment fly into each other
- **THEN** the agents of both drones are told of the contact, and other environments are not affected
