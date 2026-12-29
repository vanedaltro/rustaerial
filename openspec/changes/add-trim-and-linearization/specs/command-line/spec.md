# Spec Delta

## Purpose

Gives access to the simulator from a terminal and from scripts.

## ADDED Requirements

### Requirement: Analysis commands
The program SHALL offer trim, linearisation and sweeps.

#### Scenario: Export
- **WHEN** a linear model is computed from the command line
- **THEN** it is written to a file that NumPy and MATLAB can read
