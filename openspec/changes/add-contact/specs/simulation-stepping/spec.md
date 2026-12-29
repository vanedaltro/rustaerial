# Spec Delta

## Purpose

Advances one or many copies of a model in time.

## ADDED Requirements

### Requirement: Cost of free flight
Models that can touch something but do not SHALL step at no less than 80 percent of their speed without collision shapes.

#### Scenario: Flying above the floor
- **WHEN** a quadcopter flies 2 m above the floor
- **THEN** the benchmark shows at least 80 percent of the speed without a floor
