# Design

## Context

In a flat frame, 32-bit numbers and simple equations are enough within some kilometres. NASA published check cases for flight simulators in 2015, and JSBSim takes part in them.

## Goals / Non-Goals

**Goals:**

- Agreement with NASA's check cases.

**Non-Goals:**

- Several bodies in space, precise satellite orbits, GPU support.

## Decisions

- **The planet is a choice in the model.** It replaces the base frame and gravity, and everything above it stays the same.
- **Motion is integrated in the inertial frame in 64 bit,** as JSBSim does.
- **Contact works in a local frame** that moves with the vehicle.
- **MSIS is implemented from the published description.** The licence of the original code is checked before any use of its coefficients.

## Risks / Trade-offs

- [Many frames invite sign errors] → each conversion has its own test against published numbers.
