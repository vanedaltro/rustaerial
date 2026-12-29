# Proposal

## Why

The way the core stores data must suit the GPU. Learning late that it does not would mean rewriting the engine. The GPU backend will use WebGPU, so its limits and speed have to be measured early.

## What Changes

- Port one quadcopter without contact, and one 10-body tree, to WebGPU compute shaders in a throwaway branch.
- Measure speed, accuracy and the cost of passing data to PyTorch, on Apple and NVIDIA hardware.
- Write down the decision and what it requires of the core.

## Capabilities

### New Capabilities

- `gpu-feasibility`: evidence that WebGPU compute is fast and accurate enough

### Modified Capabilities

None.

## Impact

A report in `docs/` and possibly changes to the storage of the core. The trial code is not merged.
