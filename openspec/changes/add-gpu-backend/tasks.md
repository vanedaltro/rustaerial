# Tasks

## 1. Physics

- [ ] 1.0 In the core, search the battery voltage closer in 32 bit, and verify against 64 bit and that the CPU does not get slower
- [ ] 1.1 Port bodies, joints and integrators, and verify against the CPU
- [ ] 1.2 Port air, rotors, wings, functions and control systems, and verify each against the CPU
- [ ] 1.3 Port sensors and random numbers, and verify distributions
- [ ] 1.4 Port collision and contact, and verify resting, sliding and landing

## 2. Use

- [ ] 2.1 Implement resets, randomisation and rewards on the GPU, and verify against the CPU
- [ ] 2.2 Implement batched exchange with PyTorch and JAX, with the remedy chosen in the trial, and verify the number of copies by profile
- [ ] 2.3 Implement depth and segmentation images in batches, and verify distances
- [ ] 2.4 Publish speeds, and train the racing task on the GPU
