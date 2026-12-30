# Tasks

## 1. Detection

- [x] 1.1 Implement the quick test and all pairs of simple shapes, and verify against MuJoCo with random pairs
- [x] 1.2 Implement convex meshes and height fields, and verify against MuJoCo
- [x] 1.3 Implement selection by types, pairs and exclusions, and verify with a table of cases

## 2. Forces

- [x] 2.1 Implement the mass matrix, contact Jacobians and the Newton solver with elliptic and pyramidal cones, and verify optimality conditions on random problems
- [x] 2.2 Implement joint limits and friction loss, and verify against MuJoCo
- [x] 2.3 Verify resting, sliding, rolling and first impact against MuJoCo
- [x] 2.4 Implement contact limits, reports and the "touch means crash" mode, and verify each

## 3. Speed

- [x] 3.1 Benchmark free flight, landing and a pile of boxes in batches, and publish the results

## Proof of the scenarios

`contact` is `crates/rustaerial-format/tests/format/contact.rs`. It compares with numbers from MuJoCo, which `crates/rustaerial-format/tests/data/contact.py` stores and CI checks.

| Scenario | Proof |
|---|---|
| Random pairs | `random_pairs_touch_as_in_mujoco` in `crates/rustaerial-dynamics/tests/pairs/main.rs`: 10,230 pairs of all 33 kinds, from `pairs.py` |
| Resting drone | `the_example_lies_still_on_the_floor` in `contact`: it falls from 1 m, a little inclined. Then its forces are measured each second for 10 s |
| Sliding box | `bodies_slide_roll_and_land_as_in_mujoco` in `contact`: a box with both cones, with Runge-Kutta 4 and without friction, and a mesh. After 1 s they are less than 1e-6 m from MuJoCo |
| Excluded pair | `bodies_that_are_excluded_go_through_each_other` in `contact` |
| Hinge at its limit | `joints_come_to_rest_where_they_do_in_mujoco` in `contact`, within 1e-8 rad |
| Friction holds a joint | The same test: a hinge below its friction loss is not faster than in MuJoCo |
| Crash detection | `a_crash_names_both_bodies_in_its_step` in `crates/rustaerial-sim/tests/contact.rs` for the engine; `a_touch_can_count_as_a_crash` in `crates/rustaerial-session/tests/contacts.rs` |
| Too many contacts | `the_deepest_contacts_are_kept` in `crates/rustaerial-dynamics/src/collision/tests.rs`; the warning in `a_limit_that_is_exceeded_gives_one_warning` in `crates/rustaerial-session/tests/contacts.rs` and `exceeded_limits_are_said_once` in `crates/rustaerial-cli/tests/program.rs` |
| Flying above the floor | [docs/benchmarks.md](../../../docs/benchmarks.md#contact), by hand and not in CI: 90 to 93 % with one thread. With 8 threads the machine was too busy for a verdict, and one line of the table has 72 % |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Resting, rolling and first impact (2.3) | `bodies_slide_roll_and_land_as_in_mujoco` in `contact`: a ball and a wheel roll down a slope, a ball rolls to a stop, drones land flat, on one foot and on terrain, and boxes lie on each other. All positions are compared ten times on the way, the step of the first touch exactly, and at the end the force on each body |
| Friction, `solref`, `solimp` and `condim` | `the_forces_of_constraints_are_those_of_mujoco` and `motion_with_constraints_is_that_of_mujoco` in `contact` |
| Types, affinities, pairs and exclusions | `the_shapes_that_can_touch_are_those_of_mujoco` in `contact` |
| Bodies, position, normal and force can be read (2.4) | `a_drone_on_the_floor_says_where_it_touches_and_how_hard` in `crates/rustaerial-session/tests/contacts.rs`, `a_run_ends_with_what_touches` in `crates/rustaerial-cli/tests/program.rs` |
| Nothing is lost when a file is saved | `everything_about_contact_survives_saving` in `contact` |
| Same result with any number of threads, and after restoring | `threads_do_not_change_contacts` and `a_restored_simulation_repeats_its_contacts` in `crates/rustaerial-sim/tests/contact.rs` for balls and planes with all else the engine has, and `threads_do_not_change_contacts_of_any_form` and `a_restored_simulation_repeats_the_contacts_of_all_forms` there for heaps of all shapes on terrain. `a_cloned_workspace_finds_the_same_contacts` in `crates/rustaerial-dynamics/src/collision/tests.rs` |
| Stepping allocates nothing | `ten_thousand_steps_allocate_nothing` in `crates/rustaerial-sim/tests/allocation.rs` |

## Open

- A pile of boxes takes twice as long as in MuJoCo, see [docs/benchmarks.md](../../../docs/benchmarks.md#contact). No target asks for more, but a manipulator will.
- Models without shapes became up to 11 % slower when contact was added, although they run none of its code. `codegen-units = 1` in the release profile removes this and makes builds slower. The owner decides.
- Only macOS on Apple silicon with Rust 1.101 was run. CI has to show Linux, Windows and the minimum Rust version.
