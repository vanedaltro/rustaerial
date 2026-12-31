# python-package Specification

## Purpose
Makes the simulator available to Python and its learning libraries.

## Requirements

### Requirement: Standard interfaces
The package SHALL pass the checks of Gymnasium for single and vector environments, and of PettingZoo for several agents.

#### Scenario: Interface check
- **WHEN** the official checkers run on every task
- **THEN** they report no errors

### Requirement: Shared arrays
Observations, rewards and actions SHALL be exchanged without copying, through NumPy and DLPack.

#### Scenario: PyTorch
- **WHEN** a batch of observations is turned into a PyTorch tensor on the CPU
- **THEN** the tensor uses the memory of the simulator

### Requirement: Installation
The package SHALL install from wheels without a compiler on Linux, macOS and Windows.

#### Scenario: Fresh machine
- **WHEN** the package is installed on a machine without Rust
- **THEN** the first example runs

### Requirement: Direct simulation
Python SHALL be able to load models, step them and read named values without a task.

#### Scenario: Notebook use
- **WHEN** a user loads a file, steps it and plots a height
- **THEN** this takes at most ten lines
