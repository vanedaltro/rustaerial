# Design

## Context

JSBSim has one rigid body. MuJoCo has joint trees and a contact solver. A vehicle with tilting rotors or an arm needs trees, and the free body has to stay fast because most training uses it.

## Goals / Non-Goals

**Goals:**

- Linear cost in the number of bodies, and no cost for features a model does not use.
- The same physics code for 32 and 64 bit, one copy or many.

**Non-Goals:**

- Contact, joint limits and friction loss, which need the constraint solver of `add-contact`; a round Earth (`add-planet-model`), closed loops (`add-aerial-manipulation`).

## Decisions

- **Articulated-body algorithm in joint coordinates.** The full mass matrix is only needed for constraints and is computed when `add-contact` asks for it.
- **Compiled model and state are separate.** The model is immutable and shared; the state is a set of arrays, one per quantity, with the copy as the last index. This suits vector units and is what a GPU needs. Copies are grouped in blocks, 8 by default, and the copy is the last index within a block: threads can then work on different blocks without unsafe code, and one copy stays within few cache lines. A block of all copies gives the plain table.
- **Physics works on one copy at a time,** read from the arrays into plain lists and written back. It does not depend on how copies are stored.
- **A single free body takes a shorter path** with the same results, checked by a test.
- **Forces are added by stages in a fixed order:** air, aerodynamics, propulsion, control, contact. Later changes add stages without touching the integrator.
- **Integrators: semi-implicit Euler, RK4, implicit in velocity.** These are MuJoCo's main ones, so files keep their meaning. JSBSim's multi-step methods come with `add-planet-model`.
- **Implicit means MuJoCo's `implicitfast`,** which MuJoCo recommends: it needs only symmetric matrices, so the articulated-body algorithm can solve it. As in MuJoCo 4.2.0, a free body with nothing jointed to it also gets its gyroscopic forces and the unsymmetric part of the fluid forces, in a solve of its own. MuJoCo's full `implicit` would need Coriolis derivatives of the whole tree and is not offered.
- **RK4 turns attitudes by the Runge-Kutta-Munthe-Kaas method,** as MuJoCo does. Averaging angular velocities would only be of second order.
- **rustscape's mechanics is a second reference, not a dependency.** It builds equations for an implicit solver in 64 bit, which does not suit thousands of fast copies.
- **Attitude is a quaternion, scalar first, normalised each step,** as in both reference programs.
- **Random numbers come from a counter-based generator** keyed by seed, copy and step, so results do not depend on thread order. It is Philox4x32-10, because it needs only 32-bit integers, which shaders have.
- **A backend steps all copies many times in one call.** A GPU can then keep the states in its own memory during the call. The interface has this one function.
- **Threads come from `rayon-core`.** Starting threads of the standard library for each call costs more than a step of a small batch and allocates. Threads that stay need borrowed data to cross to them, which the standard library cannot do without unsafe code. One thread of the pool receives the whole state and shares it with the others, because calls into the pool from outside allocate now and then.
- **With one thread, stepping allocates nothing.** With several, each thread allocates a few small pieces once, when it first looks for work or waits. That happens inside the standard library and `rayon-core`, on a busy machine possibly after the first step.
- **A copy that fails keeps its last valid state.** Results that are not finite never reach the state, so training data stays clean.

## Risks / Trade-offs

- [The storage layout may not suit the GPU] → `prove-gpu-backend` tests it before much depends on it.
- [Code generic over the number type is harder to read] → one small number trait, used only in physics crates.
