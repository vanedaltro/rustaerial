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
- **Whether an equality holds is part of the state,** `Quantity::Equalities`, one number for each equality and copy. The memory of the solver has room for all of them from the start, so `CopyMut::set_equality` needs none. A session has it as `equality/<name>/active`.
- **The places of a connect or weld are two mounts,** one in each body, for bodies and for sites. The reader works out the second one from the pose in the file, as MuJoCo does, so the step has only one case.
- **Tendons are one flat list of parts,** and what a step needs of a tendon is its length, its speed and a list of terms: a velocity and how much it changes the length. Springs, limits and actuators only read it. Which velocities these are follows from the model, so the tables are flat and fixed after loading, and a graphics processor can use the same. Limits, friction loss and tendon equalities are rows with one number each in the existing solver.
- **Armature and implicit damping of tendons are rank-one corrections** (Sherman and Morrison) after the solution of the tree, tendon by tendon; the Newton solver has them in its mass matrix. MuJoCo leaves out what couples two branches of a tree, and warns. Here it is there. Those cases are compared with MuJoCo's own matrix plus the full term, solved densely.
- **Damping of a tendon is implicit only with `implicitfast` and only if its velocities are on one chain,** and a tendon that goes around a shape cannot have armature, both as in MuJoCo.
- **URDF `mimic` becomes a joint equality,** as in MuJoCo.
- **What an actuator does besides a gain and a bias is a `Law`,** with the numbers of that law and nothing else. The laws are a table of the model, and an actuator has only the number of its own: they are large, and steps of models without them became slower when they were inside of each actuator. The number of its control values and activations follows from the law, so `Actuator::controls` and `Actuator::activations` are ranges.
- **Copies:** an equality or tendon that names things in a `replicate` is made once for each copy, as in MuJoCo. One that also names something outside of the copy is made too, where MuJoCo leaves out an equality without a message: a load on each of many drones is hung up in this way.
- **How hard an equality is stays MuJoCo's decision.** With its normal softness a light and fast four-bar linkage opens by 10 mm in both programs. The scenario of 0.1 mm holds with `solref="0.004 1" solimp="0.9999 0.9999"`, where it is 0.02 mm.
- **Convex hulls are found with whole numbers.** Corners almost on an axis were lost, up to 42 mm in a search with random points, because the sign of a small volume was rounded. The corners are now put on a grid of 2^40 steps, where each sign is exact.
- **Comparison cases that were changed:** ropes around rollers are compared with contacts turned off, because they compare ropes and not how cylinders touch. The case with a limit far outside its range was replaced by a milder one: rounding grew to millimetres in 100 steps, while the accelerations in our own state agreed with MuJoCo within 8e-13.
- **Reference data:** `tests/data/forces.py` stores forces at a start and the state after some steps, `tests/format/forces.rs` compares them, and each part has its own table of cases.
- **Ropes have two forms:** a tendon with a greatest length, which is cheap, and a chain of small bodies, which can touch things. Neither needs anything new in the engine. What each can carry was measured, see below.
- **Attaching switches a prepared constraint on or off,** so memory stays fixed. The second place of each equality is part of the state (`Quantity::HeldPlaces`, 7 numbers for each equality and copy). Attaching writes there where the first place is now, seen from the second body. So nothing jumps, and each copy can hold its load differently.
- **The first place of the equality should be near the load,** because the forces act there. At the end of a lever of 1 m a load swung by 5 cm.
- **Momentum:** letting go only switches the equality off, which changes no state, and the flight after it is to the last bit that of a model without an equality. With RK4 the linear and the angular momentum then stay within 1e-9. Euler and `implicitfast` do not keep the momentum of bodies with joints, or with a centre of mass beside their origin, when these turn: for a drone with an arm it was 3e-9 and 1.7e-7 in the first step, and 2e-6 and 2.7e-5 after a second. MuJoCo gives the same numbers. So with these two the requirement of 1e-9 is only met by bodies without an arm, whose centre of mass is their origin, and by those only in the step that lets go.
- **Taking hold** keeps the linear momentum within 1e-9 for such simple bodies, and for others as well as the integrator does: 1e-6 in a second with Euler, and 3e-13 with RK4, both measured in MuJoCo with the drone above. The angular one stays as well as the equality is hard: it changed by 8.5e-5 of its value in a test where a load is stopped, and by 8.8e-5 in MuJoCo. The cause is its rule that the two forces of an equality act at two places, which are up to 0.1 mm apart meanwhile. One shared point would be exact and no longer agree with MuJoCo.
- **An attitude servo is one actuator with three outputs.** Its damping in a chain of joints is three rank-one corrections. Sensors show one number for it, with a warning, where MuJoCo shows three: the readings of a sensor have the same form for all actuators here.
- **Suction looks at the contacts of the same step,** including those in the gap.
- **Pick and place uses real contact and suction, not an equality,** because that is what has to be shown. The controller is a list of places and a speed in proportion to the way that is left, above the velocity controller that the learning environments have.
- **Terms of tasks got optional settings** (`body`, `spread`, `tools`) instead of copies with other names. They are only in the completed task if they were given, so the published policies still have the task that they were trained with. New are the commands `body` and `formation`, the observation `nearest` and the reward `crowding`.
- **A formation is one environment with 32 agents.** An episode is over for all at once, as it already was. The training program treats each agent as an environment with a policy that all share.
- **Tendons are drawn as thin capsules** between the places that the step finds, each straight part with a place in a list whose length is fixed after loading. The part that lies on a drum is not drawn. In a picture of numbers a tendon has -1, because it is no shape.
- **Rotor wash and ground effect act on loads and other vehicles** by the models of `add-vtol-aerodynamics` when that is present.

## Risks / Trade-offs

- [Heavy loads on light ropes are hard to solve] → a test states the largest ratio, `heavy_loads_hang_on_light_ropes` in `crates/rustaerial-format/tests/format/ropes.rs`. The plan was to recommend the implicit integrator, but it makes no difference: nothing implicit is in the pull of a rope. What helps a tendon is a harder limit, and what helps a chain are shorter steps.
- [Random commands make a drone climb, which is a property of the existing velocity controller] → the tasks for grasping and formation act ten times in a second.
- [A policy did not learn `grasp` in the time set for training] → the task, its settings and the policy are published as they are, with 0 % success. The reward `touching` cannot tell the box from the ground. The next thing to try is a setting of it that names a body. The owner decided that the task stays in the package, marked as not solved.
