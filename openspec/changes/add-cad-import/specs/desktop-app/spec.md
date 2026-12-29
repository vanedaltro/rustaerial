# Spec Delta

## Purpose

Lets people watch, inspect and fly models.

## ADDED Requirements

### Requirement: Guided import
The app SHALL lead the user from a CAD file to a flying model, with the 3D view showing every suggestion.

#### Scenario: Corrected suggestion
- **WHEN** a suggested rotor axis is wrong and the user turns it
- **THEN** the model file contains the corrected axis
