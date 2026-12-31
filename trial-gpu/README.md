# GPU trial

Measures whether WebGPU compute is fast and accurate enough for rustaerial. It ends in a decision, not in a backend: see `openspec/changes/prove-gpu-backend`. This folder is a cargo workspace of its own, stays in its own branch, and nothing in the project depends on it.

What came out is in `docs/gpu-trial.md` on the main branch.

```sh
python measure.py
```

This is the one command for a machine with an NVIDIA card, on Linux or Windows. It builds, compares with the CPU, measures and writes `results/this-machine.json`. [INSTRUCTIONS.md](INSTRUCTIONS.md) is for somebody who has never seen the project. On another card add `--any-gpu`.

Single parts, with Rust alone:

```sh
cargo run --release -- all --out results/this-machine.json   # everything without PyTorch
cargo run --release                                          # lists the single parts
cargo test --release                                         # fails without a GPU
```

They take the first separate graphics card. `--backend vulkan --adapter nvidia` chooses one by name, and so do the variables `TRIAL_BACKEND` and `TRIAL_ADAPTER` for the tests. The workflow `.github/workflows/gpu-trial.yml` of this branch runs the tests with Vulkan on a processor.

## What each kernel needs, and the limits

Defaults of WebGPU, from "Limits" in the [WebGPU candidate recommendation draft of 16 November 2026](https://www.w3.org/TR/2026/CRD-webgpu-20261116/). `Limits::defaults()` of [`wgpu` 31.0.1](https://docs.rs/wgpu/31.0.1/wgpu/struct.Limits.html) has the same values. The program asks for exactly these, so a kernel that needs more fails on every machine.

| Limit | Default | Quadcopter, 65,536 copies |
|---|---|---|
| Storage buffers in a stage | 8 | 3: `state`, `inputs`, `counters` |
| Size of a storage binding | 128 MiB | 7.3 MiB and 17.0 MiB; the limit is reached at about 490,000 copies |
| Size of a uniform binding | 64 KiB | 0.6 KiB for the model |
| Invocations of a work group | 256 | 64 |
| Work groups in a dimension | 65,535 | 1,024 |
| Work group memory | 16 KiB | none |

`trial-gpu probe` shows on the machine itself that a kernel at the limits works and that one beyond them is refused.

## What the arithmetic of WGSL allows

From the [WGSL candidate recommendation draft of 28 November 2026](https://www.w3.org/TR/2026/CRD-WGSL-20261128/), sections 15.7.2 to 15.7.5:

| Rule | What the shaders do |
|---|---|
| A compiler may assume that there are neither infinities nor NaN | Failures are found by looking at the bits as whole numbers. "No limit" is a large number, and equations without a solution have a flag |
| `sin` and `cos` may be wrong by 2^-11 | Attitudes use a series up to a turn of 1 rad for each step |
| A compiler may reorder sums | The summation of Kahan is not used. On Metal its carry is always zero (`probe` shows it). The charge of the battery is added in whole multiples of a power of two instead |
| A loop without an end may break other code | wgpu guards all loops. Ours all have a fixed end, so the guard is switched off with `create_shader_module_trusted`, which is `unsafe` |

## How close it is to the CPU

Largest distance between the positions on the GPU and on the CPU in 32 bit after 1 s, in metres, for 4,096 different starts with new controls every 10 steps. Euler; ImplicitFast is the same within a tenth for the lines above the limit. "Wild" flights begin faster and get harsher controls. The limit is 1e-4. `trial-gpu verify --copies 4096` repeats it.

| Model | Flight | Wild flight | Within the limit |
|---|---|---|---|
| Example drone: motors and battery | 2.4e-5 | 8.1e-5 | yes |
| The same with coefficient tables | 2.0e-5 | 6.6e-5 | yes |
| Free body; with drag and wind; rotors with a lag | 1.1e-5 | 1.3e-5 | yes |
| Motors with a current limit | 6.9e-5 | 6.9e-5 | yes |
| Motors with a commanded speed | 5.5e-5 | 2.3e-4 | **not in wild flight** |
| Motors and a weak battery | 2.2e-5 | 1.4e-3 | **not in wild flight** |
| Motors with a throttle | 2.7e-4 | 4.1e-4 | **no** |

Most of what separates 32 from 64 bit in these three is the search for the voltage of the battery, which ends at the root of the rounding error of the number type. We tried a core that searches down to 1e-6 of the voltage, in a copy that is deleted again, with the shader doing the same. The weak battery then comes within the limit (6.7e-5), and the CPU in 32 bit comes 2 to 46 times closer to 64 bit in them. Throttle (2.5e-4) and commanded speed (2.0e-4, wild) still miss it.

Where that rest arises was not found. In the same two flights the CPU in 32 bit is 3.0e-4 and 2.1e-4 m from 64 bit, and the GPU 3.3e-4 and 1.1e-4 m, so the shader is about as good as 32 bit is on the CPU, or better.

A nudge does not explain it. `cpu32_to_itself_nudged` in the results is the CPU against itself, after the speeds, masses, and numbers of rotors and batteries were moved by the smallest step of 32 bit. With the usual search that moves a drone by up to 2.9e-4 m with a throttle and 4.2e-4 m with a commanded speed, but with the closer one (`results/m2-core-searches-closer.json`) by only 2.9e-6 and 1.2e-5 m. So the large values are the coarse search reacting to the nudge.

### The tree

Largest distance of the origin of any body, with the articulated-body method of the CPU and Euler. `trial-gpu tree-verify` repeats it.

| Model | Flight | Wild flight | Within the limit |
|---|---|---|---|
| Drone with arms | 6.7e-6 | 2.1e-5 | yes |
| Tree of 10 of the benchmarks | 4.8e-6 | 5.1e-5 | yes |
| One hinge | 4.6e-6 | 1.5e-5 | yes |
| Springs, damping, armature | 4.8e-6 | 2.1e-5 | yes |
| Chain of three, undamped | 5.2e-6 | 0.12 | **not in wild flight**: 3,902 of 4,096 copies |
| Branches, undamped | 5.6e-6 | 2.0e-2 | **not in wild flight**: 3,694 of 4,096 |
| Fixed bodies between, undamped | 7.0e-6 | 1.7e-2 | **not in wild flight**: 3,904 of 4,096 |

Tumbling chains without damping are chaotic. Nudged by one rounding step, the CPU ends up to 2.3e-2, 3.0e-2 and 3.2e-3 m from itself in these three.

## What was tried for speed

### The quadcopter

16,384 copies with Euler, 200 steps, on an Apple M2 that was busy with other programs (load average about 30). Median and least of 9 rounds, in ns for each step of a copy. `trial-gpu settings` repeats it.

| Tried | Median | Least | Kept |
|---|---|---|---|
| 50 steps in a dispatch, 4 dispatches in a submission, groups of 64, all copies in one block | 3.1 | 3.1 | yes |
| Blocks of 8 copies, as the CPU has them | 2.6 | 2.6 | as good |
| Blocks of 1, 32 or 64 copies | 3.0 to 3.1 | 3.0 | as good |
| Blocks of 1 copy, 1 step in a dispatch | 13.5 | 13.3 | no |
| Groups of 16 | 4.4 | 4.4 | no |
| Groups of 32, 128 or 256 | 3.1 to 3.6 | 3.1 | as good |
| 1 step in a dispatch, 200 dispatches in a submission | 8.8 | 8.6 | no |
| 10 steps in a dispatch, 1 dispatch in a submission | 4.2 | 4.1 | for learning |
| With the guards of wgpu for loops | 6.8 | 6.7 | no |
| Without its guards for indices too | 3.0 | 3.0 | no: gains nothing |
| Numbers of the model as constants of the shader instead of a uniform buffer | 384 | 376 | no |

- **Steps in a dispatch decide most.** Reading and writing a copy costs about twice as much as a step.
- **The blocks of 8 of `BatchState` suit the GPU.** Its arrays are copied into the buffers as they are.
- **Constants are a trap:** with them a step took more than 100 times as long. The likely reason, which was not looked into, is that every access copies the whole array.
- An idle GPU runs slowly at first, so measurements make the same steps once before the clock starts.

### The tree and the network

- **Working memory in the shader limits the tree.** Packing it from about 520 to 400 bytes for each body took a step from 70 to 80 down to about 45 ns. Two changes led to this conclusion, not a profiler.
- WGSL promises only 8,192 bytes of private memory (section 2.4), which is enough for 20 bodies. Neither naga nor wgpu checks it, so our kernel does. Larger trees would need a storage buffer for it, which was not tried.
- Loops over the bodies are twice as fast as one call for each body (37 against 77 ns).
- The factorised mass matrix is as fast as the articulated-body method for the drone, and faster from 10 bodies on in the test trees (29 against 35 ns for 10 bodies, 92 against 114 for 19).
- The loop guard of wgpu costs the tree nothing, unlike the quadcopter.
- Work groups of 256 copies are 30 to 39 % slower for the tree than the best size, 32 or 128.
- naga 31.0.1 writes Metal code that does not compile if a `vec3f` member of a uniform structure, followed by a number, is used in `matrix * (member - ...)`. Naming the member with `let` first avoids it.
- The network of a policy took 1.14 ms for each action of 16,384 copies with a dot product for each output, and 0.45 to 0.74 ms with weights in pieces of 4 by 4. Weights in a uniform buffer gained at most 15 %, within the noise.

## Files

| File | Content |
|---|---|
| `shaders/copies.wgsl` | For all kernels: buffers, where a number is, the loop over steps, failures |
| `shaders/math.wgsl` | For all kernels: matrices and attitudes |
| `shaders/propeller.wgsl`, `drivetrain.wgsl`, `quadrotor.wgsl` | The quadcopter |
| `shaders/tree.wgsl`, `tree_articulated.wgsl`, `tree_composite.wgsl` | The tree, with two methods to solve it |
| `shaders/exchange.wgsl` | Observations, rewards, new episodes and the network of a policy |
| `src/gpu.rs`, `layout.rs`, `batch.rs` | Device, packed buffers, stepping, times |
| `src/quadrotor.rs` | From a compiled model to a kernel; refuses what it cannot simulate |
| `src/tree.rs`, `tree_check.rs` | The same for trees, and their measurements |
| `src/exchange.rs`, `exchange.py` | Learning environments for PyTorch, and what the exchange costs |
| `measure.py`, `INSTRUCTIONS.md` | Everything with one command |
| `results/m2*.json` | What the report is made of. The part `limits` of `m2.json` was computed again from the same measurements after `measure.py` learned to report both readings of the accuracy limit |
| `src/compare.rs`, `probe.rs`, `speed.rs` | The measurements |
| `src/models.rs`, `machine.rs` | Models and starts; what the numbers were measured on |
