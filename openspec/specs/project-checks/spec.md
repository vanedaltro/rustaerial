# project-checks Specification

## Purpose
Keeps the project buildable, consistent and legally clean.

## Requirements

### Requirement: Single check command
The project SHALL provide one command that runs formatting, lints, tests, dependency policy and specification validation, and CI SHALL run the same command.

#### Scenario: Failing check
- **WHEN** any check fails
- **THEN** the command exits with an error and names the check

### Requirement: Supported platforms
Every check SHALL pass on Linux, macOS and Windows without a GPU.

#### Scenario: Machine without a GPU
- **WHEN** the checks run on a machine without a GPU
- **THEN** they pass, and tests that need one are reported as skipped

### Requirement: Dependency policy
Linked dependencies SHALL use a licence on an allow-list.

#### Scenario: Copyleft dependency
- **WHEN** a dependency under the GPL or LGPL is added to a default build
- **THEN** the check fails and names it
