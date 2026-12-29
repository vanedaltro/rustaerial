# Spec Delta

## Purpose

Records whether and how the engine can run on GPUs.

## ADDED Requirements

### Requirement: Measured decision
The project SHALL publish a report with speed, accuracy, the cost of data exchange, hardware, versions and a decision against limits set beforehand.

#### Scenario: Report
- **WHEN** the trial is finished
- **THEN** the report states go or no-go for each limit, with the commands to repeat the measurements

### Requirement: Consequences for the core
The report SHALL list every change that the core needs.

#### Scenario: Layout problem
- **WHEN** the trial finds a storage layout that is unsuitable
- **THEN** a change to the core is proposed before 0.3 begins
