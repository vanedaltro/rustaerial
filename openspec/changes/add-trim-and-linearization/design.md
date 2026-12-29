# Design

## Context

JSBSim trims one axis at a time or by simplex search. A VTOL has more controls than equations, so many steady states exist and one has to be chosen.

## Goals / Non-Goals

**Goals:**

- A clear answer when no steady state exists.

**Non-Goals:**

- Control design methods; other packages do this well.

## Decisions

- **Trim is a bounded least-squares problem,** with a preference such as least power when there are more controls than equations.
- **JSBSim's modes are ready settings** of the same solver.
- **Linear models by central differences in 64 bit,** with step sizes tested for each state. Exact derivatives need a differentiable engine, which is in the backlog.
- **Batches solve many trims together,** which makes sweeps fast.

## Risks / Trade-offs

- [Tables have corners, which disturb solvers] → restarts from several points, and the remaining error is reported.
