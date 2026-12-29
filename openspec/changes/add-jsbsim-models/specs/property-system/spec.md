# Spec Delta

## Purpose

Gives every value a name.

## ADDED Requirements

### Requirement: JSBSim names
Values SHALL be readable and, where JSBSim allows it, writable by JSBSim's names in its units.

#### Scenario: Two names for a height
- **WHEN** the height is read as `position/h-sl-ft` and by its SI name
- **THEN** both describe the same height

### Requirement: Own properties
Files SHALL be able to define properties with starting values.

#### Scenario: Unknown property
- **WHEN** a function uses a property that nothing defines
- **THEN** loading fails and names the function and line
