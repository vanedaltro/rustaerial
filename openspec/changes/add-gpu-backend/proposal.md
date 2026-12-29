# Proposal

## Why

Learning from images or with very large batches needs more speed than a CPU offers. It should work on any common graphics card, not only on NVIDIA.

## What Changes

- Run all physics needed for learning on the GPU, with WebGPU compute shaders.
- Exchange observations and actions in whole batches, with as few copies as possible.
- Test every feature against the CPU.

## Capabilities

### New Capabilities

- `gpu-simulation`: stepping batches on the GPU

### Modified Capabilities

None.

## Impact

New crate `rustaerial-gpu`, built on `wgpu`; an optional part of the Python package.
