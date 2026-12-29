# Spec Delta

## Purpose

Lifts vehicles by gas that is lighter than air.

## ADDED Requirements

### Requirement: Gas cells
The system SHALL simulate cells and ballonets of hydrogen, helium and air, with pressure, temperature, valves and blowers.

#### Scenario: Weather balloon
- **WHEN** JSBSim's weather balloon rises to 20 km in both programs
- **THEN** its height over time agrees within 1 percent

### Requirement: Added mass
Bodies SHALL accept added mass.

#### Scenario: Light sphere
- **WHEN** a sphere much lighter than air is released
- **THEN** its first acceleration matches the closed form within 0.1 percent

### Requirement: Moored airship
Airships SHALL be able to stand at a mast.

#### Scenario: Mast
- **WHEN** JSBSim's ZLT-NT is moored in a crosswind
- **THEN** it turns into the wind
