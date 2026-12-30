# rigid-body-dynamics Specification

## Purpose
Moves free bodies and trees of joints under the forces applied to them.

## Requirements

### Requirement: Joint trees
The system SHALL simulate trees of rigid bodies joined by free, ball, hinge and slide joints, with damping, stiffness, armature and reference positions.

#### Scenario: Free tumbling body
- **WHEN** a body with three different moments of inertia spins freely for 10 s at a step of 1 ms with RK4
- **THEN** its attitude matches the reference within 1e-6 rad and its energy changes by less than 1e-8 relative

#### Scenario: Double pendulum
- **WHEN** a two-link pendulum swings for 10 s
- **THEN** joint angles match MuJoCo with the same integrator within 1e-6 rad

### Requirement: Forces at any point
The system SHALL accept forces and torques at any point of any body, in body or world axes.

#### Scenario: Force away from the centre of mass
- **WHEN** a force acts at a distance from the centre of mass
- **THEN** the body receives the matching torque

### Requirement: Moving mass
The mass and inertia of a body SHALL be changeable during a simulation.

#### Scenario: Payload released
- **WHEN** a body loses mass while flying at constant velocity
- **THEN** its velocity does not jump
