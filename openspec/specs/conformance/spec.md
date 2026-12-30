# conformance Specification

## Purpose
Compares results with JSBSim, MuJoCo and closed-form solutions.

## Requirements

### Requirement: Independent references
Each case SHALL name its reference, the version of the program that made it, and a tolerance with a reason.

#### Scenario: Result outside the tolerance
- **WHEN** a result differs by more than the tolerance
- **THEN** the case fails and reports the quantity, the time and the size of the difference

### Requirement: Reproducible references
Reference files SHALL be reproducible by a script in the repository.

#### Scenario: Regenerating
- **WHEN** the references are made again with the pinned versions
- **THEN** they agree with the stored files within the stated tolerance

### Requirement: Compatibility report
The project SHALL generate a report that lists every case with its largest error.

#### Scenario: Report without evidence
- **WHEN** a feature has no case
- **THEN** the report lists it as unverified
