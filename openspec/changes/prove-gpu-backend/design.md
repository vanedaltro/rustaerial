# Design

## Context

The GPU backend uses WebGPU through `wgpu`, which the renderer needs anyway. It runs on Metal, Vulkan and DX12, so one set of shaders covers Apple, NVIDIA and AMD.

Limits found in the source of `wgpu` 31.0.1:

- By default a shader stage can use 8 storage buffers, each bound up to 128 MiB. Hardware may allow more on request.
- 64-bit floats in shaders are available only on Vulkan, and are described as 16 to 64 times slower. Physics on the GPU is therefore 32 bit.
- Compiled pipelines can be kept on disk only on Vulkan.

## Goals / Non-Goals

**Goals:**

- A decision based on numbers, taken before 0.3.

**Non-Goals:**

- A usable GPU backend.

## Decisions

- **Limits are set before measuring.** Go requires all of: at least 10 times the speed of all CPU cores on a desktop NVIDIA card at 16,384 copies; agreement with the 32-bit CPU version within 1e-4 m after 1 s; the same shaders on Metal and Vulkan.
- **The trial includes the implicit motor update and one table lookup,** since these are the parts that differ from published examples.
- **Shaders are written in WGSL, separately from the CPU code.** This means two versions of the physics. Tests against the CPU keep them in agreement.
- **State is packed into a few buffers,** with one region per quantity, because one buffer per quantity would exceed the default limit of 8.
- **Passing data to PyTorch is measured for whole batches through the CPU,** the way that works on every platform. The report states its share of the time for a step.
- **If a speed or accuracy limit is missed, the project stays with the CPU** and 0.6 is dropped or replaced.
- **Official documentation is read for each kernel feature used,** because this field changes quickly.

## Risks / Trade-offs

- [No NVIDIA machine at hand] → rent one for the measurements. This is planned for the start of release 0.6, before `add-gpu-backend`. Until then the decision stays open: `docs/gpu-trial.md` has the command.
- [Copying to PyTorch takes most of the time] → the report compares two remedies: running the policy in a shader and copying once per rollout, or sharing memory between Vulkan and CUDA.
