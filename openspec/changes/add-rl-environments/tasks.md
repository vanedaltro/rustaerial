# Tasks

## 1. Environments

- [x] 1.1 Implement batches on all cores with automatic reset, and verify that results do not depend on the number of threads
- [x] 1.2 Implement terms for observation, reward and end, and verify each with a test
- [x] 1.3 Implement the action levels with their controllers, and verify step responses
- [x] 1.4 Implement randomisation, and verify distributions and repeatability
- [x] 1.5 Implement several vehicles per environment, and verify collisions between them

## 2. Python

- [x] 2.1 Implement the package with shared arrays, and verify memory addresses and the release of the lock
- [x] 2.2 Implement the Gymnasium and PettingZoo interfaces, and verify them with the official checkers
- [x] 2.3 Build wheels for three platforms, and verify installation without a compiler

## 3. Tasks

- [x] 3.1 Implement the five tasks, train each with an existing PPO library, and publish settings, curves and policies. **One of the three seeds of `landing` misses our goal of 90 % (89.8 %)**, see [Open](#open)
- [x] 3.2 Measure environment steps per second with and without contact and sensors, next to other simulators on the same machine, and publish the script

## Proof of the scenarios

`env` is the folder `crates/rustaerial-env/tests/env`, and `python` is `crates/rustaerial-python/tests`.

| Scenario | Proof |
|---|---|
| Finished environment | `the_reset_modes_differ_only_in_when` and `an_end_and_the_time_limit_are_never_mixed_up` in `env/episodes.rs`: the last observation, the reason and the first observation of the next episode, in all three ways to begin it |
| Rate commands | `turn_rates_are_reached_in_a_fifth_of_a_second` in `env/control.rs`: roll and pitch, both directions, up to the largest command, for each of the test vehicles, and it stays there for another 0.2 s. `the_heading_rate_never_overshoots` and `the_heading_stays_while_the_vehicle_moves` have the turn about z, which takes longer |
| Learned hover | Trained with each of three seeds on macOS: all succeed in 1,000 of 1,000 episodes. "Stays" means at every moment from 2 s to the end of the episode at 5 s. Trained twice, with the same policies to the last bit. `python training/evaluate.py --check training/results/*/*` flies all published policies again, in the published and the fresh episodes, and compares. The workflow *Python* runs it with `--other-processor`, which allows what chance does to other episodes; `test_a_published_policy_still_flies` in `python/test_training.py` does it with 100 episodes. No test repeats the trainings, which take minutes |
| Repeatable variation | `one_seed_gives_the_same_episodes_after_every_reset` in `env/variety.rs` |
| Two drones | `both_vehicles_are_told_that_they_touch_and_others_are_not_affected` in `env/vehicles.rs` |
| Interface check | `python/test_interfaces.py`: the checkers of Gymnasium, PettingZoo and Stable-Baselines3 for every task, and again with each of the five action levels |
| PyTorch | `test_pytorch_uses_the_same_memory` in `python/test_arrays.py` |
| Fresh machine | The job `install` in `.github/workflows/python.yml`, which runs `examples/first_flight.py` without Rust, passed on Linux and Windows in the [first run](https://github.com/vanedaltro/rustaerial/actions/runs/52866938296). The macOS wheel was built and installed on a Mac by hand |
| Notebook use | `test_plotting_a_height_takes_at_most_ten_lines` and `test_examples_run` in `python/test_package.py` |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Results do not depend on threads (1.1) | `threads_change_nothing_in_32_bit` and `_in_64_bit` in `env/episodes.rs`, `threads_change_nothing_whatever_is_random` in `env/variety.rs`, `all_tasks_run_and_do_not_depend_on_threads` in `env/examples.rs` |
| Each term (1.2) | `crates/rustaerial-env/src/terms/tests.rs`; terms written in Python equal the built-in ones in `env/own.rs` and `python/test_batch.py` |
| Step responses of all action levels (1.3) | `env/control.rs`, with vehicles that differ from the model too |
| Distributions of everything that can vary (1.4) | `everything_is_spread_as_the_task_says` and `delays_differ_between_episodes` in `env/variety.rs`, `draws_have_the_right_moments` in `crates/rustaerial-env/src/distribution.rs` |
| Collisions (1.5) | `a_collision_ends_only_its_own_environment` and `the_ground_is_no_vehicle` in `env/vehicles.rs` |
| Memory and lock (2.1) | `test_every_array_stays_in_its_place_and_changes_there`, `test_other_threads_run_during_a_step`, `test_whoever_writes_all_the_same_changes_no_flight`, `test_a_forked_process_can_drop_the_old_and_make_new_ones` and `test_arrays_outlive_their_batch` in `python/test_arrays.py` |
| The five tasks cannot be cheated, and can be solved (3.1) | `env/examples.rs`, with simple policies written by hand, and `a_rotor_in_the_bar_of_a_gate_is_a_crash` |
| Trainings can be repeated and judged (3.1) | `python/test_training.py`: what PPO is told at the end of an episode, the saved policy against the trained one, lessons, the limit of the noise, when an episode is a success, and that published policies belong to the published settings and tasks |
| Five trained tasks (3.1) | `training/results`. 14 of 15 policies reach their goal; seed 3 of `landing` does not, with 89.8 % of the published and 89.2 % of 1,000 fresh episodes. Goals, results and flights are in [docs/learning.md](../../../docs/learning.md#the-published-policies), and time, load and failed attempts in [docs/benchmarks.md](../../../docs/benchmarks.md#trainings) |
| Steps per second (3.2) | `crates/rustaerial-python/benches`, with the numbers in [docs/benchmarks.md](../../../docs/benchmarks.md#learning-environments) |
| Stepping allocates nothing | `steps_and_resets_allocate_nothing` in `crates/rustaerial-env/tests/allocation.rs` |
| Not finite, and terms that fail | `what_is_not_finite_ends_only_its_own_environment` in `env/episodes.rs`, `an_observation_that_is_not_finite_ends_the_episode_with_or_without_history` in `env/own.rs`, `a_term_that_panics_leaves_the_arrays_in_their_place` in `env/entries.rs` |
| Mistakes in a task are explained | `mistakes_are_named_with_what_would_be_right` in `env/tasks.rs`, `wrong_settings_are_explained` in `crates/rustaerial-env/src/terms/tests.rs` |

## Open

- 2.3: the macOS wheel is only built in CI when somebody starts the workflow by hand, because GitHub had no runner for it.
- 3.1: **`landing` depends strongly on the seed, and one of its three published seeds misses the goal of 90 %** (97.2, 96.4 and 89.8 %). Twelve variants were tried with the present controller. Eight were trained to the end, two of them with only two seeds: single seeds reached 72.2 to 98.2 %, and in no variant did all of them reach 90 %. The settings were chosen by looking at the published episodes; all policies also flew 1,000 fresh ones, and both numbers are published. The search was stopped, because going on until three seeds pass would only find luck. A way to train landing reliably is not found.
- 3.1: the policies have flown in this simulator only. Those of `race` command jumps that a real drone would not like, because the task does not make them cost anything.
- With drones that differ widely from the model, a turn rate is within 13 % after 0.2 s and within 5 % only after 0.5 s.
- The wheel has no licence texts of the Rust crates compiled into it. That needs a tool that collects them, and must be done before the first release. Nothing is published so far.
- With more threads than free cores, a small batch is slower than with one thread, see [docs/benchmarks.md](../../../docs/benchmarks.md#learning-environments).
- The other known limits are in [docs/learning.md](../../../docs/learning.md#known-limits).
