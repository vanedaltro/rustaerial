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
- **Compiled model and state are separate.** The model is immutable and shared; the state is a set of arrays, one per quantity, with the copy as the last index. This suits vector units and is what a GPU needs.
- **A single free body takes a shorter path** with the same results, checked by a test.
- **Forces are added by stages in a fixed order:** air, aerodynamics, propulsion, control, contact. Later changes add stages without touching the integrator.
- **Integrators: semi-implicit Euler, RK4, implicit in velocity.** These are MuJoCo's main ones, so files keep their meaning. JSBSim's multi-step methods come with `add-planet-model`.
- **rustscape's mechanics is a second reference, not a dependency.** It builds equations for an implicit solver in 64 bit, which does not suit thousands of fast copies.
- **Attitude is a quaternion, scalar first, normalised each step,** as in both reference programs.
- **Random numbers come from a counter-based generator** keyed by seed, copy and step, so results do not depend on thread order.

## Risks / Trade-offs

- [The storage layout may not suit the GPU] → `prove-gpu-backend` tests it before much depends on it.
- [Code generic over the number type is harder to read] → one small number trait, used only in physics crates.
