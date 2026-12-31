# Design

## Context

This change starts only if the trial in `prove-gpu-backend` said go. That is open: the speed on an NVIDIA card is measured first, at the start of release 0.6. That design lists the limits of WebGPU, and `docs/gpu-trial.md` has the results behind the decisions below. The CPU backend is the reference, and 0.5 has settled the physics.

## Goals / Non-Goals

**Goals:**

- Users change one argument, not their model.

**Non-Goals:**

- Several GPUs, 64-bit physics on the GPU, a separate CUDA backend, features meant for single flights such as the round Earth.

## Decisions

- **WebGPU through `wgpu`, with physics in WGSL.** It runs on Metal, Vulkan and DX12, and the renderer already uses it.
- **The arrays of the core are copied into the buffers as they are.** Blocks of 8 copies were as fast as any other layout. One buffer has the state and one the inputs, with a region for each quantity. A batch whose buffer would exceed 128 MiB, the default limit of a binding, is cut into several.
- **A dispatch makes several steps.** Reading and writing a copy takes as long as about two steps, so one dispatch covers all steps of an action.
- **The shader has working memory of its own, packed and at most 8,192 bytes for each copy,** the least that WGSL promises. That was enough for trees of 20 bodies. The backend checks it, because `wgpu` does not. Larger trees are refused until working memory in a buffer is measured.
- **Every loop has a fixed end, and the loop guard of `wgpu` is off.** With it, a step of the quadcopter takes twice as long. This needs one `unsafe` call, kept in one place with its reason.
- **No step relies on compensated sums, on infinity or NaN, or on the built-in sine and cosine.** WGSL lets a compiler reorder sums and ignore such values.
- **Support is stated for each feature.** A model that needs something missing is refused with a list. It never falls back silently.
- **Functions and control systems use their compiled list,** turned into WGSL for each model.
- **Contact uses the fixed limits of the CPU version** and a fixed number of solver steps.
- **Positions are relative to an origin for each copy,** so that 32 bits are enough.
- **Camera images are drawn for whole batches,** depth first, on the same device as the physics, so positions need no copy.
- **Data for learning libraries is copied once per action and direction by default,** which works with any policy. The trial proposes to add a policy of plain layers that runs in the shader, with one copy per rollout. With 16,384 copies it was 2.7 to 4.4 times as fast as the default on an Apple M2. Memory shared between Vulkan and CUDA would serve one vendor only, and is judged after measuring on NVIDIA.
- **Tolerances are published for each part,** if whoever decides on the trial accepts that. The example quadcopter stays within 1e-4 m after 1 s. Motors that follow a throttle or a commanded speed did not always. There the CPU in 32 bit is not within 1e-4 m of 64 bit either, even if it searches the battery voltage closer. Where the rest between GPU and CPU arises was not found, so their tolerance is set after task 1.0 and a search for the cause.

## Risks / Trade-offs

- [Shader compilation takes long] → pipelines are reused within a process, and kept on disk on Vulkan, the only platform where `wgpu` 31 supports it.
- [CPU and GPU versions of the physics drift apart] → each ported feature has a test that compares them, and a change to one fails until the other follows.
- [`wgpu` changes often] → a pinned version, updated together with the renderer.
