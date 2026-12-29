# Spec Delta

## Purpose

Provides the air that vehicles move through.

## ADDED Requirements

### Requirement: Non-standard days
The system SHALL accept offsets and gradients for temperature and pressure, and humidity.

#### Scenario: Hot day
- **WHEN** sea-level temperature is raised by 20 °C
- **THEN** density at 1,000 m matches JSBSim within 0.01 percent
