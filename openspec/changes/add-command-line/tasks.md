# Tasks

## 1. Session

- [x] 1.1 Implement named values with units and search, and verify that every state of the example has one
- [x] 1.2 Implement load, run, pause, step, reset and change, and verify that a paused and resumed run equals an uninterrupted one
- [ ] 1.3 Implement recording to CSV and Parquet, and verify times and values

## 2. Program

- [x] 2.1 Implement `check`, `run`, `convert`, `inspect` and `bench` with JSON output, and verify exit codes
- [ ] 2.2 Write a first tutorial from installation to hover, and verify its commands in CI

## Proof of the scenarios

`session` is `crates/rustaerial-session/tests/`, `program` is `crates/rustaerial-cli/tests/program.rs`.

| Scenario | Proof |
|---|---|
| First flight | `a_first_flight_reports_its_end_and_writes_a_recording` in `program`; the hover in `docs/tutorial.md` |
| Script use | `a_script_gets_the_place_of_each_mistake` and `every_kind_of_end_has_its_exit_code` in `program` |
| Changed mass | `a_changed_mass_is_used_and_the_file_stays` in `program`: the flight equals that of an edited file, byte for byte |
| Same result everywhere | `a_session_and_the_program_write_the_same_recording` in `program`: the session called directly, and the program, in CSV and Parquet. The other interfaces do not exist yet |
| Search | `a_search_lists_values_with_units` in `program`, `a_search_finds_all_values_of_a_battery` in `session/values.rs` |
| Recording rate | `a_recording_at_100_hz_has_a_row_every_10_ms` in `session/recording.rs` |
| Real time | `ten_seconds_in_real_time_take_ten_seconds` in `session/runs.rs`. It takes 10 s, so `cargo xtask check` leaves it out and CI has a step for it. On a busy Apple M2 it took 10.001 s |

What the requirements say beyond their scenarios:

| Part | Proof |
|---|---|
| Step, start, duration and seed | `start_step_duration_and_seed_can_be_set` in `program` |
| JSON from every command | `run`, `check`, `inspect` and `bench` in the tests above, `convert` in `a_model_is_converted_there_and_back`, all in `program` |
| Every state, input and parameter has a path, unit and description | `every_value_of_the_example_has_path_unit_and_description` in `session/values.rs`, and the tests in `crates/rustaerial-session/src/tests.rs` |
| Pausing, stepping, resetting | `pauses_steps_speeds_and_threads_do_not_change_the_result` in `session/runs.rs` |
| No file is lost | `a_recording_replaces_only_what_it_may`, `a_refused_run_costs_no_file`, `a_model_is_converted_there_and_back` and `a_run_that_is_stopped_leaves_its_recording` in `program`; `files_are_not_replaced_by_accident` in `session/recording.rs`; `session/files.rs` |
| Tutorial and help cannot become wrong | `every_command_does_what_the_page_says` and, in a CI step, `the_installation_gives_the_program` in `crates/rustaerial-cli/tests/tutorial.rs`; `the_examples_in_the_help_work` in `program` |

## Exit criteria of release 0.1

| Criterion in `ROADMAP.md` | Proof |
|---|---|
| The example hovers in both | Here `the_example_hovers_with_a_quarter_of_its_weight_on_each_motor` in `rustaerial-format/tests/format/rotors.rs`, in MuJoCo `rustaerial-format/tests/data/saved.py` |
| Rigid-body motion agrees with MuJoCo within 1e-6 over 10 s | Conformance case `free-flight`, new: position, velocity, attitude and angular velocity of a thrown, tumbling body. The largest difference is 8e-13. Also `tumbling-body` and `double-pendulum` |

## Open

- 1.3 waits for a decision of the owner about the licence of `tiny-keccak`, see `design.md`. Until then `cargo xtask deny` fails.
- 2.2 waits for the first run in CI. On a Mac, all commands of the tutorial passed, with the installation from a local folder; `git clone` was not run.
- Only macOS on Apple silicon with Rust 1.101 was run. CI has to show Linux, Windows and the minimum Rust version.
