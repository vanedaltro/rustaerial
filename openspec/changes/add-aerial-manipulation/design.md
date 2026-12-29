# Design

## Context

The contact solver already handles constraints in the form that MuJoCo uses for equalities and tendon limits, so these join the same system.

## Goals / Non-Goals

**Goals:**

- MuJoCo files of common arms and grippers work.

**Non-Goals:**

- Muscles, soft bodies, fine finger manipulation.

## Decisions

- **Equalities and tendons are rows in the existing solver,** with MuJoCo's meaning.
- **Ropes have two forms:** a tendon with a maximum length, which is cheap, and a chain of small bodies, which can touch things.
- **Attaching switches a prepared constraint on or off,** so memory stays fixed.
- **Rotor wash and ground effect act on loads and other vehicles** by the models of `add-vtol-aerodynamics` when that is present.

## Risks / Trade-offs

- [Heavy loads on light ropes are hard to solve] → the implicit integrator is recommended, and a test states the largest ratio.
