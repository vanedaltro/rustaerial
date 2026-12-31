# Design

## Context

Aerial Gym, MuJoCo-Drones-Gym and Crazyflow already train multirotors quickly on GPUs. This project offers winged and jointed vehicles, realistic propulsion and good speed without an NVIDIA card.

## Goals / Non-Goals

**Goals:**

- Training limited by the learner, not by the simulator.
- A new task without Rust.

**Non-Goals:**

- Learning algorithms; use the existing libraries. GPU stepping (`add-gpu-backend`).

## Decisions

- **The batch is the basic unit,** and a single environment is a batch of one.
- **Tasks are assembled from ready terms** for observation, reward, end and randomisation, named in Python or in the file. Terms written in Python receive whole batches.
- **Actions have levels: motor, thrust with body rates, attitude, velocity, position.** Published work uses all of them, and the lower controllers run in the engine.
- **End and time limit are reported separately, and the last observation is kept.** Mixing them is a common learning error.
- **NumPy arrays and DLPack share memory with the engine.** The step releases Python's lock.
- **32-bit floats by default, 64-bit as an option.**

## Risks / Trade-offs

- [Speed is lost in Python] → rewards and observations have built-in versions, and the benchmark includes them.
- [Reward terms with hidden mistakes] → each has a unit test, and trained policies are stored with their settings.
