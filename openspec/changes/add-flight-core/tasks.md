# Tasks

## 1. Foundations

- [x] 1.1 Implement the number trait, spatial algebra, quaternions and frames, and verify against published examples in 32 and 64 bit
- [x] 1.2 Implement the compiled model and the field-by-field state, and verify that 1,000 copies equal 1,000 single runs

## 2. Dynamics

- [x] 2.1 Implement the articulated-body algorithm with all joint types, and verify against MuJoCo on random trees of up to 20 bodies
- [x] 2.2 Implement the shorter path for a single free body, and verify that it agrees with the general one
- [x] 2.3 Implement the three integrators, and verify their order of accuracy by halving the step
- [x] 2.4 Implement changing mass and forces at points, and verify momentum balance

## 3. Air

- [x] 3.1 Implement the standard atmosphere and constant wind, and verify against the published table
- [x] 3.2 Implement both fluid models, and verify against MuJoCo

## 4. Running

- [x] 4.1 Implement save and restore, seeds and per-copy failure reports, and verify repeatability across thread counts
- [x] 4.2 Add benchmarks for a free body and a 10-body tree, alone and in batches, and publish the results with the machine used

## Proof of the scenarios

A case is a folder in `conformance/cases/`; the others are tests, with their file in `crates/`.

| Scenario | Proof |
|---|---|
| Free tumbling body | Case `tumbling-body`, against the exact solution and MuJoCo |
| Double pendulum | Case `double-pendulum` |
| Force away from the centre of mass | `forces_at_points_agree_with_mujoco` in `rustaerial-model/src/tests.rs`, `accelerations_agree_with_mujoco_in_64_bit` in `rustaerial-dynamics/tests/dynamics/mujoco.rs` |
| Payload released | `releasing_a_payload_does_not_change_the_velocity` and `releasing_a_payload_keeps_the_momentum` in `rustaerial-dynamics/tests/dynamics/mass.rs` |
| Published table | `atmosphere_matches_the_printed_tables` in `rustaerial-flight/src/tests.rs` |
| Drifting with the wind | `drifting_with_the_wind` in `rustaerial-flight/src/tests.rs` |
| Falling box | Cases `falling-box` and `falling-box-implicitfast` |
| Different thread counts | `a_thousand_copies_do_not_depend_on_the_number_of_threads` in `rustaerial-sim/tests/simulation.rs`, also in 32 bit |
| One copy fails | `a_failed_copy_is_reported_and_the_others_continue` in the same file |
| Continue from a saved state | `a_restored_simulation_repeats_the_original` in the same file |
| Allocation test | `ten_thousand_steps_allocate_nothing` in `rustaerial-sim/tests/allocation.rs`, for one thread |

## Open

- The requirement "Steps without allocation" holds fully with one thread. With several, each thread allocates a few small pieces once, possibly after the first step (`design.md`). The test allows at most 4 for each thread. The owner has to decide whether the requirement gets this exception.
- Only macOS on Apple silicon with Rust 1.101 was run. CI has to show Linux, Windows and the minimum Rust version.
- In 32 bit, a joint tree that moves at several km/s fails: rounding of its large velocity disturbs the small joint speeds more and more. The 10-body tree of the benchmarks failed after 13 minutes of free fall, and after 2.5 minutes at 8 km/s without gravity. It ran for 50 minutes at 100 m/s, and in 64 bit it did not fail. No requirement covers this.
