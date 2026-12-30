# model-files Specification

## Purpose
Reads, checks, converts and writes vehicle and world descriptions.

## Requirements

### Requirement: MuJoCo files
The system SHALL read MuJoCo XML, including includes, default classes, frames, replicas and attached models, with the meaning MuJoCo gives them.

#### Scenario: Same compiled model
- **WHEN** a file from the comparison set is loaded
- **THEN** masses, inertias, joint axes and positions match MuJoCo within 1e-9 relative

#### Scenario: Unsupported element
- **WHEN** a file contains an element that is not supported
- **THEN** a warning names the element and its line, and strict mode refuses the file

### Requirement: Aerial block
The system SHALL read an aerial block from custom text, from a plain element or from a separate file, with the same result.

#### Scenario: Two forms
- **WHEN** a model is converted from portable to plain and back
- **THEN** the compiled models are identical

#### Scenario: Portable file in MuJoCo
- **WHEN** a file written in portable form is opened in MuJoCo
- **THEN** it loads without errors

### Requirement: References between halves
Aerial elements SHALL refer to bodies, sites, joints and actuators by name.

#### Scenario: Unknown name
- **WHEN** a rotor names an actuator that does not exist
- **THEN** the error gives the line and the nearest existing name

### Requirement: Useful errors
Loading SHALL report every mistake it finds with file, line and element, and SHALL never panic.

#### Scenario: Damaged files
- **WHEN** randomly damaged files are loaded
- **THEN** each gives an error or a valid model

### Requirement: Published schema
The aerial block SHALL have a published schema that editors can use, and a version.

#### Scenario: Newer version
- **WHEN** a file asks for a newer major version
- **THEN** it is refused with both version numbers

### Requirement: URDF files
The system SHALL read URDF links, joints, limits, inertias and meshes.

#### Scenario: Public robot
- **WHEN** a public URDF robot is loaded
- **THEN** its total mass and joint count match the file

### Requirement: Units
Numbers SHALL be SI unless a unit is given, and a unit of the wrong kind SHALL be an error.

#### Scenario: Inches
- **WHEN** a rotor has a diameter of 10 with the unit inch
- **THEN** it becomes 0.254 m
