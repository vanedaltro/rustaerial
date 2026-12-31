# simulation-stepping Specification

## Purpose
Advances one or many copies of a model in time, with repeatable results.

## Requirements

### Requirement: Repeatable results
The same model, seed, inputs and backend SHALL give bit-identical results on the same machine, whatever the number of threads.

#### Scenario: Different thread counts
- **WHEN** 1,000 copies run with one thread and with eight
- **THEN** all states are identical

### Requirement: Independent copies
Many copies of one model SHALL run together, each with its own state, inputs and parameters.

#### Scenario: One copy fails
- **WHEN** the state of one copy becomes invalid
- **THEN** that copy is reported and stopped, and the others continue

### Requirement: Save and restore
The complete state SHALL be savable and restorable, including random numbers.

#### Scenario: Continue from a saved state
- **WHEN** a simulation continues from a saved state
- **THEN** it gives the same results as the original run

### Requirement: Steps without allocation
Stepping SHALL allocate no memory after the first step.

#### Scenario: Allocation test
- **WHEN** 10,000 steps run under an allocation counter
- **THEN** the counter stays at zero

### Requirement: Cost of free flight
Models that can touch something but do not SHALL step at no less than 80 percent of their speed without collision shapes.

#### Scenario: Flying above the floor
- **WHEN** a quadcopter flies 2 m above the floor
- **THEN** the benchmark shows at least 80 percent of the speed without a floor
