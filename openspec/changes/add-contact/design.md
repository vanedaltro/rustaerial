# Design

## Context

MJCF files carry contact parameters that only make sense with MuJoCo's soft convex formulation. MuJoCo is Apache-2.0, so its published method and code may be used with its notice.

## Goals / Non-Goals

**Goals:**

- Landing gear, propeller guards, walls, gates and terrain, with results close to MuJoCo.
- No cost for vehicles in free flight.

**Non-Goals:**

- Soft bodies, precise grasping, equality constraints (`add-aerial-manipulation`).

## Decisions

- **MuJoCo's convex formulation and a Newton solver.** An impulse solver such as Rapier's is faster to add but would give `solref` and `solimp` another meaning.
- **Collision for simple shapes is our own; convex meshes use a GJK and EPA implementation from `parry3d` at first.** Our own version is needed for the GPU and is written then.
- **Contacts have a fixed maximum per copy, sized from the model.** Batches need fixed memory. Overflow is reported.
- **A quick test by bounding boxes comes first,** so a vehicle in the air pays almost nothing.
- **Tasks can choose "touch means crash".** Many learning tasks end at contact and need no solver.

## Risks / Trade-offs

- [Contact is chaotic, so long comparisons fail] → compare resting forces, sliding distance and first impact, not long trajectories.
- [Many edge cases] → random scenes compared with MuJoCo.
