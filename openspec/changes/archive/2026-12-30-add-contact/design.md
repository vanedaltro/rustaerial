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
- **All collision is our own, also GJK and EPA for convex meshes.** The first plan was to use `parry3d` for these. Version 0.31.1 has a suitable licence (Apache-2.0), but it cannot be used here: it works with one number type for each build and not with a generic one, its EPA makes three lists and a heap for each pair, so stepping would allocate, and it brings about ten more crates. Ours has fixed memory and can move to a GPU.
- **Contacts have a fixed maximum per copy, sized from the model.** Batches need fixed memory. Overflow is reported.
- **A quick test by bounding boxes comes first,** so a vehicle in the air pays almost nothing.
- **Tasks can choose "touch means crash".** Many learning tasks end at contact and need no solver. The mode and the most contacts are options of the engine and values of a session, `contact/mode` and `contact/most`, and not part of the `<aerial>` block: the same vehicle is used in tasks of both kinds.

## How it fits together

### What the model has

The builder answers every question that does not depend on the motion, so that a step does not ask it again. The compiled model has flat lists, in 32 or 64 bit:

- `shapes`: for each its form, sizes, body, and the sphere and box around it. Meshes and height fields are ranges in shared lists of vertices, triangles and heights.
- `shape_pairs`: all pairs that can touch, in MuJoCo's order without `midphase`. Types, affinities, explicit pairs, exclusions and the rule for parents and children are used up here. Each names its values in `contact_parameters`, where equal ones are stored once.
- `limits` and `friction_losses`: the joints that have them.
- `contact_capacity`: the most contacts of a copy at one moment. It is the sum of what all pairs can have, but not more than 8 for each shape or 100, whichever is larger. The option `contact_capacity` replaces that. A file gives it as `nconmax`, which MuJoCo 4.2.0 reads but no longer obeys.

The list of pairs grows with the square of the number of moving shapes. That is right for vehicles and wrong for thousands of loose parts, so the builder refuses too many. A sorted sweep can replace the loop over the pairs later without a change elsewhere.

### What is stored, and where

| What | Where | Size |
|---|---|---|
| Start of the solver: the accelerations it found last (`WarmStart`) | In each copy | One number for each velocity, none if the model has no constraints |
| Record: the first pair that touched, the most contacts left out, and the steps in which the solver did not finish (`Record`) | In each copy | 3 numbers, none if nothing can touch and the model has no constraints |
| Contacts, constraint rows, memory of the solver | In the workspace of a thread | Fixed by the model |

Contacts and rows follow from the state, so storing them for each copy would cost memory, and time to save and restore, for nothing. Whoever wants to see the contacts of a copy asks `Simulation::contacts`, which calculates them again. A backend on a GPU needs the same: buffers of fixed size, one workspace for each group of copies that it runs at once.

The warm start changes how the solver gets to its result, so it belongs to the state: without it, a restored run would differ in its last bits. It is saved, restored, reset and checked for values that are not finite like all other quantities.

If there are more contacts than fit, the deepest stay, in the order of their pairs. The record keeps the largest number left out since the last reset. Stepping prints nothing. A session looks at the records after each run and gives a warning once until the next reset. It does the same for steps in which the solver did not finish.

### The two stages

`dynamics::forward` calls them for every evaluation of the forces, as MuJoCo does:

1. Motion of the bodies, then rotors at the start of a step.
2. **Collision** (`collision::Contacts::find`): spheres, then boxes, then `narrow::collide` for the pairs that are left. It gives position, frame, distance and both shapes.
3. Applied forces, force stages, actuators, springs and dampers.
4. **Constraints** (`constraint::prepare`): which contacts, limits and friction losses act. If none does, the step goes on as if there were none.
5. The accelerations without constraints, with the plain mass matrix.
6. `constraint::solve`: the accelerations with constraints, the force along each velocity, and that of each contact.
7. Euler with damping and `implicitfast` solve the equations of motion once more, with implicit damping and the forces of step 6. For `RungeKutta4` and `forward`, step 6 already is the result.

`RungeKutta4` does all of this four times. Only the first counts for the record of a touch, because the others are guesses within the step.

The mode `Detect` ("touch means crash") stops after stage 2 for contacts. Joint limits and friction loss still act.

### How two shapes are compared

`collision/narrow.rs` chooses the method. All numbers are relative to the second shape, so that a place far from the origin costs no accuracy.

| Pair | Method |
|---|---|
| Plane and anything | Formulas, up to 4 points |
| Spheres and capsules with each other, sphere and cylinder | Formulas |
| Boxes with boxes, spheres and capsules | Formulas of MuJoCo, up to 8 points |
| All others without terrain | GJK, and EPA if they overlap |
| Terrain and anything | The same for each triangle near the shape, with all below it as a prism |

- **GJK and EPA** (`gjk.rs`, `epa.rs`): capsules and spheres are lines and points with a radius that is added at the end. So their contacts are seldom deep, and GJK alone is enough. EPA accepts any start that is not flat, because the distances of its faces have a sign. It ends after `convex_iterations`, at most 200, and then takes the shortest way out that it has seen. So there always is a valid answer.
- **Several points** (`faces.rs`): the model has the flat faces of each mesh, with triangles put together that are less than 0.3 degrees apart. Faces and edges that are less than 5.1 degrees apart, as in MuJoCo, give up to 4 points.
- **Terrain** (`height_field.rs`): walls between prisms are not real. A point on one goes to the surface instead, or is left out if the neighbour has it.

### How it was compared with MuJoCo

`crates/rustaerial-dynamics/tests/pairs` has 10,230 random pairs of all 33 kinds, and 210 with parallel faces, equal places or extreme sizes. MuJoCo runs with 200 iterations, because with 35 it is up to 6 mm off for ellipsoids.

- Contact or none agrees for all of them, except for those within 1e-5 m of the limit, which are not compared.
- With the same options, and one point for each pair (`multiccd` off), distances agree within 1e-6 m, positions within 5e-5 m and normals within 1e-4. With the usual 35 iterations, distances are within 5e-5 m, and in 32 bit within 1e-4 m.
- In terrain, contact or none is compared for all 1,860 pairs, but distances only for the 281 that are above it and up to 5 cm deep, a fifth of a cell. Deeper ones have several ways out, and the programs choose differently. The first such pair is 5.5 cm deep in MuJoCo and 6.7 cm here. Distances agree ten times less closely than for other pairs, because a point that is pushed out to the surface depends on where the search ended.

Where both can truly differ: shapes in the same place have many shortest ways out. Two faces that are not quite parallel can give another number of points (fewer than 10 of the pairs). Where there are several points, their places can differ by centimetres, and so can the motion right after landing. The tests compare only their number. There are two causes. The end of a cylinder counts as a polygon with 16 corners, and several choices of four have the same largest area, so rounding decides. And of the edges of a mesh that are nearly level, we take the most level one, but MuJoCo can take another that is level enough. With a margin, some of MuJoCo's distances on terrain change by up to a centimetre, ours do not.

### How the solver works

`constraint/newton.rs` is Newton's method on MuJoCo's cost, with its options for iterations, tolerances and the start.

- **Matrices** (`matrix.rs`, `jacobian.rs`): the mass matrix comes from the bodies that hang on each joint. Each row is stored from the diagonal to the last velocity that it can be coupled with, by masses or by any contact, and is factored from the last velocity to the first. So parts that do not touch cost nothing for each other. If everything can touch, the memory grows with half the square of the number of velocities.
- **Errors are kept, not calculated again.** Each iteration adds what the step changes to the errors `J a - r`, as MuJoCo does. If they came from the accelerations each time, their rounding, times the stiffness of a hard contact, would be larger than its force.
- **Line search**: Newton's method for the slope, inside an interval that always gets smaller.
- **The end** comes when the cost can fall by less than the tolerance, and the forces fit the accelerations. Each velocity counts relative to its own inertia; MuJoCo takes the mean inertia of the model, which hides the error of a light part on a heavy one. It also comes when only rounding is left, so a tolerance of zero is possible. Then a few searches use hundreds of iterations for the last digits. Whatever happens, there are at most `iterations`, and `Workspace::solver` says whether the search succeeded.
- **A limit for how hard a constraint can be** (`least_regularization`): 8 times the rounding error, relative to how easily its bodies move. It matters for almost no friction in a pyramidal cone in 32 bit.

It was tested with 4000 random problems, half of them with masses that differ by 1e6, friction of 1e-5 and contacts that work against each other. In 64 bit all end, after 4 to 9 iterations on average. In 32 bit, ordinary ones are right within 1e-4 of the largest acceleration, with 3 of 1000 left open at most. For the extreme ones 32 bit are not always enough: 12 % of the accelerations are wrong by more than a percent with pyramidal cones, and 1 % with elliptic ones. Most of these are not reported, because the solver did find the best that its rounded matrix allows. Such models need 64 bit.

## Risks / Trade-offs

- [Contact is chaotic, so long comparisons fail] → compare resting forces, sliding distance and first impact, not long trajectories.
- [Many edge cases] → random scenes compared with MuJoCo.
