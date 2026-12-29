# Spec Delta

## Purpose

Creates simulation models from CAD data.

## ADDED Requirements

### Requirement: File formats
The system SHALL read STL, OBJ, glTF, and STEP with assemblies and part names, without extra software.

#### Scenario: STEP assembly
- **WHEN** a STEP assembly of a quadcopter is opened
- **THEN** every part appears with its name, position and mass

#### Scenario: Unknown surface
- **WHEN** a STEP file contains a surface that cannot be read
- **THEN** the message names the part and the surface

### Requirement: Mass properties
The system SHALL compute mass, centre of mass and inertia from closed meshes and densities, and SHALL adjust them to a weighed mass.

#### Scenario: Known body
- **WHEN** a cylinder is imported as a fine mesh
- **THEN** mass and inertia match the closed form within 0.5 percent

#### Scenario: Open mesh
- **WHEN** a mesh has holes
- **THEN** a warning names the part, and no volume is assumed silently

### Requirement: Collision shapes
The system SHALL make simple collision shapes within a given limit on number and error.

#### Scenario: Limit
- **WHEN** a frame is reduced to at most 16 pieces
- **THEN** no more are made, and the largest distance from the original is reported

### Requirement: Marking parts
The user SHALL be able to mark rotors, joints and sensors, with suggestions to confirm.

#### Scenario: Suggested rotors
- **WHEN** a quadcopter with four propeller parts is imported
- **THEN** four rotor positions and axes are suggested

### Requirement: Model output
The result SHALL be a normal model file that opens in MuJoCo.

#### Scenario: Complete path
- **WHEN** the example CAD quadcopter is imported with a weighed mass and a chosen motor
- **THEN** it hovers without editing the file

### Requirement: Drag draft
The system SHALL draft drag areas from the shape, marked as estimates.

#### Scenario: Estimate shown
- **WHEN** a model is imported
- **THEN** the file contains drag areas and a comment that they are estimates
