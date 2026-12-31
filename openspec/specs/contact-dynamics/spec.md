# contact-dynamics Specification

## Purpose
Lets vehicles touch the ground, walls, objects and each other.

## Requirements

### Requirement: Collision shapes
The system SHALL detect contact between planes, spheres, capsules, ellipsoids, cylinders, boxes, convex meshes and height fields.

#### Scenario: Random pairs
- **WHEN** 10,000 random pairs of shapes are tested
- **THEN** contact or no contact agrees with MuJoCo except where the gap is below 1e-5 m

### Requirement: Friction and softness
Contact forces SHALL follow the friction, `solref`, `solimp` and `condim` values of the file.

#### Scenario: Resting drone
- **WHEN** the example quadcopter lies on the floor
- **THEN** the contact forces equal its weight within 0.1 percent and it does not creep more than 1 mm in 10 s

#### Scenario: Sliding box
- **WHEN** a box slides down a slope
- **THEN** its distance after 1 s agrees with MuJoCo within 1 percent

### Requirement: Choice of pairs
Contact types, affinities, explicit pairs and exclusions SHALL select which shapes can touch.

#### Scenario: Excluded pair
- **WHEN** two bodies overlap and are excluded
- **THEN** no force acts between them

### Requirement: Joint limits and friction loss
Joints SHALL respect their limits and friction loss, with the softness given in the file.

#### Scenario: Hinge at its limit
- **WHEN** a loaded hinge swings into its limit and comes to rest
- **THEN** its angle agrees with MuJoCo within 1e-4 rad

#### Scenario: Friction holds a joint
- **WHEN** the torque on a hinge is smaller than its friction loss
- **THEN** the hinge creeps no faster than in MuJoCo

### Requirement: Contact reports
Contacts SHALL be readable with bodies, position, normal and force.

#### Scenario: Crash detection
- **WHEN** a propeller guard hits a wall
- **THEN** the contact names both bodies at the step in which it happens

### Requirement: Bounded memory
The number of contacts per copy SHALL have a limit, and exceeding it SHALL be reported.

#### Scenario: Too many contacts
- **WHEN** a scene produces more contacts than the limit
- **THEN** the deepest ones are kept and a warning is given once
