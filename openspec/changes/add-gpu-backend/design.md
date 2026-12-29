# Design

## Context

This change starts only if the trial in `prove-gpu-backend` said go. That design lists the limits of WebGPU. The CPU backend is the reference, and 0.5 has settled the physics.

## Goals / Non-Goals

**Goals:**

- Users change one argument, not their model.

**Non-Goals:**

- Several GPUs, 64-bit physics on the GPU, a separate CUDA backend, features meant for single flights such as the round Earth.

## Decisions

- **WebGPU through `wgpu`, with physics in WGSL.** It runs on Metal, Vulkan and DX12, and the renderer already uses it.
- **Support is stated for each feature.** A model that needs something missing is refused with a list. It never falls back silently.
- **Functions and control systems use their compiled list,** turned into WGSL for each model.
- **Contact uses the fixed limits of the CPU version** and a fixed number of solver steps.
- **Positions are relative to an origin for each copy,** so that 32 bits are enough.
- **Camera images are drawn for whole batches,** depth first, on the same device as the physics, so positions need no copy.
- **Data for learning libraries is copied once per step and direction by default.** The trial decides whether to add a policy that runs in a shader or memory shared with CUDA.

## Risks / Trade-offs

- [Shader compilation takes long] → pipelines are reused within a process, and kept on disk on Vulkan, the only platform where `wgpu` 31 supports it.
- [CPU and GPU versions of the physics drift apart] → each ported feature has a test that compares them, and a change to one fails until the other follows.
- [`wgpu` changes often] → a pinned version, updated together with the renderer.
