# Tasks

What needs an NVIDIA card is a task of its own, so that a tick means done. Nothing was left out.

## 1. Trial

- [x] 1.1 Read the current WebGPU, WGSL and `wgpu` documentation, note the limits each kernel meets, and verify with a minimal kernel on Metal
- [x] 1.2 Port the quadcopter to WGSL with packed state, and verify against the CPU in 32 bit
- [x] 1.3 Port the 10-body tree, and verify the same way
- [x] 1.4 Verify the minimal kernel, the quadcopter and the tree on Vulkan. Done with a software driver in the [run of 31 December 2026](https://github.com/vanedaltro/rustaerial/actions/runs/52890677556); a real card comes with 2.4

## 2. Decision

Tasks 2.4 and 2.5 are done at the start of release 0.6, before `add-gpu-backend`. The change stays open until then.

- [x] 2.1 Measure 1 to 65,536 copies on Apple hardware, separating compilation, transfer and stepping
- [x] 2.2 Measure a step with observations and actions exchanged with PyTorch on Apple hardware, and compare the remedies if copying dominates
- [x] 2.3 Write the report and propose the changes it calls for
- [ ] 2.4 Measure 1 to 65,536 copies and the exchange with PyTorch on a desktop NVIDIA card, with `trial-gpu/measure.py` of the trial's branch
- [ ] 2.5 Add the results of 2.4 to the report, and decide: go or no-go
