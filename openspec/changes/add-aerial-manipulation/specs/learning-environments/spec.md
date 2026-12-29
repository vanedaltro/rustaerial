# Spec Delta

## Purpose

Turns models into tasks that a policy can learn.

## ADDED Requirements

### Requirement: Manipulation and swarm tasks
The system SHALL include tasks for grasping, slung loads and formation flight.

#### Scenario: Formation
- **WHEN** 32 drones form a grid in one environment
- **THEN** each receives its own observation and reward
