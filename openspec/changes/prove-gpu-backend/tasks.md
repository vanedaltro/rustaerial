# Tasks

## 1. Trial

- [ ] 1.1 Read the current WebGPU, WGSL and `wgpu` documentation, note the limits each kernel meets, and verify with a minimal kernel on Metal and Vulkan
- [ ] 1.2 Port the quadcopter to WGSL with packed state, and verify against the CPU in 32 bit
- [ ] 1.3 Port the 10-body tree, and verify the same way

## 2. Decision

- [ ] 2.1 Measure 1 to 65,536 copies on Apple and NVIDIA hardware, separating compilation, transfer and stepping
- [ ] 2.2 Measure a step with observations and actions exchanged with PyTorch, and compare the remedies if copying dominates
- [ ] 2.3 Write the report and propose the changes it calls for
