# Spec Delta

## Purpose

Steps many copies of a model on a GPU.

## ADDED Requirements

### Requirement: Same results within tolerance
GPU results SHALL agree with the CPU in 32 bit within published tolerances.

#### Scenario: Free flight
- **WHEN** the example quadcopter flies 1 s with random commands on both
- **THEN** positions agree within 1e-4 m

#### Scenario: Landing
- **WHEN** 1,000 copies land on both
- **THEN** resting positions agree within 1 mm

### Requirement: Stated support
Models with unsupported features SHALL be refused with a list of them.

#### Scenario: Unsupported part
- **WHEN** a model uses a part that only the CPU supports
- **THEN** the message names the part and suggests the CPU

### Requirement: Graphics cards
The GPU backend SHALL run on Metal, Vulkan and DX12 without vendor-specific software.

#### Scenario: Same model on two cards
- **WHEN** the example quadcopter runs on an Apple and on an NVIDIA GPU
- **THEN** both agree with the CPU within the published tolerances

### Requirement: Few copies
Observations, rewards and actions SHALL be exchanged with learning libraries in whole batches, and all other state SHALL stay on the GPU.

#### Scenario: Training with PyTorch
- **WHEN** a training runs with PyTorch
- **THEN** the profile of a step shows at most one transfer in each direction

### Requirement: Repeatable on one device
Runs with the same seed, device and version SHALL be identical.

#### Scenario: Two runs
- **WHEN** a batch runs twice
- **THEN** all states are identical

### Requirement: Published speed
Speed SHALL be published with model, batch size, hardware, versions and script.

#### Scenario: Honest comparison
- **WHEN** a speed is published
- **THEN** compilation time and sensor settings are stated next to it
