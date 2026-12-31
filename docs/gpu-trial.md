# GPU trial

Can the engine run on graphics cards through WebGPU, fast and accurately enough? This is the report of the change [`prove-gpu-backend`](../openspec/changes/prove-gpu-backend/design.md), measured on 30 and 31 December 2026.

## The answer

**The decision is open.** The limit for speed is about a desktop NVIDIA card. We have none, so it is not measured, and nothing here is an estimate for it.

What the trial shows on an Apple M2:

- The GPU steps 16,384 quadcopters about 24 times as fast as all CPU cores, and 16,384 trees of ten bodies about 12 times.
- The example quadcopter and the tree stay within 1e-4 m of the CPU. Some variants of them do not.
- The same shaders run on Vulkan, with a driver that imitates a card on the processor. No real card with Vulkan was tried.
- The storage of the core suits the GPU as it is.
- For learning, the gain is much smaller as long as PyTorch chooses each action through the CPU: 2 times instead of 24.

| Limit, set before the trial | Measured | Result |
|---|---|---|
| At least 10 times the speed of all CPU cores, on a desktop NVIDIA card with 16,384 copies | **Not measured** | **Open** |
| Within 1e-4 m of the 32-bit CPU after 1 s | On Metal: example quadcopter 8.1e-5 m, tree of ten 2.1e-5 m, the worst of 4,096 copies in wild flight. Three variants of the motors and three undamped trees miss it, see [accuracy](#accuracy). On NVIDIA: not measured | **Open.** Met by the two models of the trial, missed by variants |
| The same shaders on Metal and Vulkan | Without any change, they pass all accuracy tests on Metal and on Vulkan with the software driver llvmpipe. For DX12 they were only translated | **Met,** though not on a real card with Vulkan |

The design does not say for which models the second limit holds. Read strictly, for all of them, it is missed. Whoever decides has to settle this as well; we did not change the limit.

What is needed to decide is one run on a desktop computer with an NVIDIA card, see [below](#how-to-repeat-it).

## Speed

Time in ns for each step of a copy, with Euler and 2 ms. Medians of 9 rounds for the quadcopter and 5 for the tree, in which GPU and CPU took turns. The CPU ran in 32 bit. "Times as fast" compares with all 8 threads.

| Copies | Quadcopter: GPU | 8 threads | 1 thread | Times as fast | Tree: GPU | 8 threads | 1 thread | Times as fast |
|---|---|---|---|---|---|---|---|---|
| 1 | 19,957 | 469 | 463 | 0.02 | 47,369 | 2,180 | 2,124 | 0.05 |
| 16 | 679 | 288 | 473 | 0.4 | 2,934 | 1,171 | 2,164 | 0.4 |
| 256 | 46.5 | 126 | 468 | 2.7 | 217 | 520 | 2,176 | 2.4 |
| 1,024 | 24.2 | 117 | 472 | 4.8 | 58.9 | 449 | 2,177 | 7.6 |
| 4,096 | 5.7 | 118 | 470 | 21 | 40.0 | 469 | 2,156 | 12 |
| **16,384** | **4.6** | **111** | **480** | **24** | **38.3** | **447** | **2,166** | **12** |
| 65,536 | 2.7 | 112 | 495 | 41 | 36.4 | 453 | 2,170 | 12 |

- **Quadcopter:** `examples/quadrotor.xml` with four rotors, motors, battery and drag, without contact and sensors. Its motors need the implicit update that the design asks for.
- **Tree:** a made-up drone with two arms and a camera, ten bodies and nine hinges.
- **The machine was busy,** as always here: a load average of 13 to 20 on eight cores. This slows the CPU more than the GPU. In the three runs that we kept, with loads from 13 to 32, the quadcopter was 24, 24 and 33 times as fast and the tree 12, 12 and 18 times. A run with a busier CPU can give more. The table shows the run of all sizes in which the CPU was fastest. Beside the least CPU time in [benchmarks](benchmarks.md#quadcopter-with-rotors), 86 ns, the quadcopter is 19 times as fast. Beside the least CPU time for the tree in this run, 387 ns, that is 10 times.
- **These are the fastest settings of the CPU here.** 64 bit, four threads, and a build for just this processor were not clearly faster.

Other models with 16,384 copies:

| Model | GPU | 8 threads | Times as fast |
|---|---|---|---|
| Quadcopter, coefficients from tables | 9.9 | 132 | 13 |
| Quadcopter, ImplicitFast | 6.8 | 165 | 24 |
| Quadcopter, with all guards of `wgpu` | 9.7 | 117 | 12 |
| [Tree of 10 of the benchmarks](benchmarks.md#setup) | 35.1 | 352 | 10 |

What comes on top of the steps:

| | Quadcopter | Tree |
|---|---|---|
| Compilation, the first time | 211 ms | 264 ms |
| Compilation, when the system has it already | 3 ms | 2 ms |
| Upload of everything, 16,384 copies | 1.5 ms | 3.0 ms |
| Download of the states, 16,384 copies | 0.5 ms | 0.5 ms |
| Upload and download, 65,536 copies | 4.3 and 1.4 ms | 10.3 and 1.1 ms |
| For comparison: 100 steps of 16,384 copies | 7.6 ms | 63 ms |

Handing over nothing and waiting for it takes 0.18 ms, so small batches cannot be fast.

## Accuracy

Largest distance between GPU and CPU in 32 bit after 1 s, in metres, over 4,096 copies with new commands every 10 steps. For the tree it is the farthest of all bodies. Expected values always come from the CPU engine. "Wild" flights tumble, with full differences between the rotors and pushes on the arms. The last two columns are for wild flight and belong to the CPU alone: how far 32 bit is from 64 bit, and how far 32 bit is from itself if the speeds, masses and rotor and battery numbers change by one rounding step.

| Model | Flight | Wild flight | Copies within 1e-4, wild | 32 to 64 bit | 32 bit, nudged |
|---|---|---|---|---|---|
| Example quadcopter | 2.4e-5 | 8.1e-5 | all | 1.6e-4 | 1.3e-5 |
| with coefficient tables | 2.0e-5 | 6.6e-5 | all | 1.2e-4 | 1.9e-5 |
| with a current limit | 6.9e-5 | 6.9e-5 | all | 1.2e-4 | 3.2e-5 |
| with a commanded speed | 5.5e-5 | **2.3e-4** | 4,084 | 7.9e-4 | 4.2e-4 |
| with a weak battery | 2.2e-5 | **1.4e-3** | 4,095 | 3.9e-3 | 3.1e-4 |
| with a throttle | **2.7e-4** | **4.1e-4** | 4,086, and 4,040 in normal flight | 6.6e-3 | 2.3e-4 |
| Drone with arms | 6.7e-6 | 2.1e-5 | all | 2.3e-5 | 1.6e-5 |
| Tree of 10 of the benchmarks | 4.8e-6 | 5.1e-5 | all | 3.1e-5 | 4.3e-5 |
| Undamped chain of three | 5.2e-6 | **0.12** | 3,902 | 1.1e-2 | 2.3e-2 |
| Undamped branches | 5.6e-6 | **2.0e-2** | 3,694 | 3.0e-2 | 3.0e-2 |
| Undamped, fixed bodies between | 7.0e-6 | **1.7e-2** | 3,904 | 1.0e-2 | 3.2e-3 |

Bold numbers miss the limit. ImplicitFast gives the same picture. What we know about the misses:

- **The search for the battery voltage stops early in 32 bit.** It ends when a step of the search is below 0.03 % of the voltage. In a copy of the core that searches down to 1e-6, the weak battery came within the limit (6.7e-5), and the CPU in 32 bit came 2 to 46 times closer to 64 bit in the three variants.
- **Throttle and commanded speed miss it also with the closer search,** with 2.5e-4 m in normal and 2.0e-4 m in wild flight. We did not find out where this rest arises. In these two flights the CPU in 32 bit is about as far from 64 bit, 3.0e-4 and 2.1e-4 m, and the GPU is 3.3e-4 and 1.1e-4 m from it. So the GPU is about as good as 32 bit is on the CPU, or better. One rounding step at the start does not explain the rest: with the closer search it moves the CPU by only 2.9e-6 and 1.2e-5 m. The larger numbers for these two in the last column of the table come from the coarse search.
- **Undamped tumbling chains are chaotic.** The value that 99 % of the copies stay below is nearly the same between CPU and nudged CPU as between CPU and GPU. The worst copies of the chain and of the tree with fixed bodies are 5 times further off on the GPU. We did not follow them one by one.

A drone with arms was also tried with starting rates up to 30 rad/s, where one of 1,024 copies missed the limit (1.4e-4), and with arms of 0.01 to 100 times their mass, where none did.

**On Vulkan** the tests ran on Linux with llvmpipe of Mesa 25.2.8, in the [run of 31 December 2026](https://github.com/vanedaltro/rustaerial/actions/runs/52890677556). Over 256 copies, all quadcopters stay within 2.8e-5 m, also those with a throttle, a commanded speed or a weak battery, and the drone with arms within 1.5e-5 m. The three undamped trees miss the limit there too, with 1.3e-3 to 5.2e-3 m in wild flight. This is a sixteenth of the copies in the table, and more copies find worse cases, so the two cannot be compared line by line. It says nothing about speed.

## Passing data to PyTorch

The task `hover` without contact, five steps for each action, a policy with two layers of 64. All three ways end with the same tensors of a rollout in PyTorch. Million actions per second, medians, with a load average of 17 to 23:

| Copies | CPU engine | GPU, each action through the CPU | GPU, policy in the shader |
|---|---|---|---|
| 256 | 0.37 | 0.28 | 0.40 |
| 1,024 | 0.46 | 0.73 | 1.5 |
| 4,096 | 0.67 | 0.95 | 3.6 |
| 16,384 | 0.81 | 1.7 | 7.4 |
| 65,536 | 0.83 | 2.0 | 10.5 |

PyTorch ran on the CPU here. On the Apple GPU, 16,384 copies made 2.2 million with an exchange for each action and 6.1 with the policy in the shader.

- **Copying takes most of the time only with PyTorch on a GPU or in small batches.** With 16,384 copies, copies and waiting are 9 % of an action if PyTorch runs on the CPU, where the policy takes 73 %, and 39 % if it runs on the Apple GPU.
- **First remedy, the policy in the shader with one copy per rollout:** 4.4 times as fast as the exchange with 16,384 copies, and it works on every platform. The published `hover` policy succeeds in 1,000 of 1,000 episodes, and its mean return is 689.05 against 689.10 on the CPU. The price: the shader fixes the form of the network, and every observation and reward has to be written a second time in WGSL.
- **Second remedy, memory shared between Vulkan and CUDA:** not tried, only read about. `wgpu` cannot create such a buffer itself. It would take unsafe code to allocate it, wrap it for `wgpu`, import it into CUDA and hand it to PyTorch. It serves NVIDIA only and still needs a hand-over for each action.
- **A faster simulator alone hardly speeds up training today.** The published `hover` training makes about 17,000 actions per second, and one thread simulates about 300,000. By these numbers simulation is roughly 6 % of it. Neither PPO's updates nor the value network are in the table.

## What the core and the plan need

| Change | Reason | Where |
|---|---|---|
| None to how states are stored | With 50 steps in a dispatch, blocks of 1, 8, 32, 64 or all copies differ by less than 20 %, and the blocks of 8 of `BatchState` are the fastest for the quadcopter. Its arrays are copied into the buffers as they are | |
| Search the battery voltage closer in 32 bit | It causes up to 6.6e-3 m of error after 1 s, also without a GPU. What it costs on the CPU is not measured | Task 1.0 of [`add-gpu-backend`](../openspec/changes/add-gpu-backend/tasks.md) |
| Working memory of its own for the shader | It decides the speed of the tree. WGSL promises only 8,192 bytes, enough for 20 bodies, and `wgpu` does not check it. The core's `Workspace` is too large | Its design |
| Several steps in a dispatch | Reading and writing a copy costs about as much as two steps: 9.3 ns with one step, 3.9 with 10, 3.1 with 50 | Its design |
| Switch off the loop guard of `wgpu` | It doubles the time of the quadcopter's step, though not the tree's. This takes one `unsafe` call, and every loop needs a fixed end | Its design |
| Cut large batches into several buffers | The default 128 MiB of a binding are reached at about 490,000 quadcopters or 150,000 trees, and by the record of a rollout with 65,536 copies and 32 actions | Its design |
| Publish a tolerance for each part, if the misses above are accepted | With a throttle or a commanded speed, not even the CPU in 32 bit stays within 1e-4 m of 64 bit | Its design |

So no change to the core is proposed before 0.3.

## What was tried and did not help

- **Numbers of the model as constants in the shader:** more than 100 times slower. The reason was not found.
- **Compensated summation:** Metal's compiler removes it, as WGSL allows. The charge of the battery is added in whole multiples of a power of two instead.
- **Work groups** of 32 to 256 copies are equal within 20 % for the quadcopter, and 16 is 40 % slower. For the tree, 256 is 30 to 39 % slower than the best size, which was 32 in one run and 128 in another.
- **A factorised mass matrix** instead of the articulated-body method: equal for the drone with arms, 17 to 32 % faster for test trees of 10 to 19 bodies. A backend should choose with numbers from NVIDIA.
- **No guard for indices:** gains nothing, so it stays on.

## Hardware, versions and sources

| | |
|---|---|
| Machine | Apple M2, 4 fast and 4 slow cores, GPU with 10 cores, 24 GB, on mains power |
| System | macOS 26.7, Metal |
| Versions | rustaerial at `f20f5fe`, Rust 1.101.0, `wgpu` and `naga` 31.0.1, Python 3.13.5, PyTorch 2.16.0 |
| Limits asked for | The defaults of WebGPU. No kernel needs more: 3 storage buffers for the steps, 7 for learning, of 8 |

- [WebGPU, draft of 16 November 2026](https://www.w3.org/TR/2026/CRD-webgpu-20261116/), "Limits"
- [WGSL, draft of 28 November 2026](https://www.w3.org/TR/2026/CRD-WGSL-20261128/), 2.4 for private memory, 15.7 for rounding, reordered sums and the accuracy of `sin` and `cos`
- [`wgpu` 31.0.1](https://docs.rs/wgpu/31.0.1/wgpu/), and the source of it, `wgpu-hal` and `naga`
- [CUDA Programming Guide 13.5](https://docs.nvidia.com/cuda/cuda-programming-guide/04-special-topics/graphics-interop.html), on memory from Vulkan
- R. Featherstone, *Rigid Body Dynamics Algorithms*, chapters 6 and 7

## How to repeat it

The trial is not part of the project. It is in the folder `trial-gpu` of the branch [`gpu-trial`](https://github.com/vanedaltro/rustaerial/tree/gpu-trial), with these results in `trial-gpu/results`.

```sh
python measure.py             # on Linux or Windows with an NVIDIA card
python measure.py --any-gpu   # on this Mac: 17 minutes
```

It builds everything, compares with the CPU, measures GPU and CPU, and writes one file, `results/this-machine.json`, with each limit beside what was measured. For accuracy it gives both readings of the limit, for the two models of the trial and for all 16, and names those that miss it. `trial-gpu/INSTRUCTIONS.md` is for somebody who has never seen the project. It also fixes in advance how the numbers are read. The command ran completely on this Mac. On Linux only the Rust part ran, with Vulkan in CI, and on Windows nothing did.
