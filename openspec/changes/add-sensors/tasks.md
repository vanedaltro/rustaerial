# Tasks

## 1. Sensors

- [x] 1.1 Implement the true values of all sensors, and verify against MuJoCo or closed forms
- [x] 1.2 Implement the chain of errors with history, and verify noise by Allan deviation and delays by step inputs
- [x] 1.3 Implement the magnetic field from the World Magnetic Model, and verify against its published test values

## 2. Format

- [x] 2.1 Read MuJoCo sensors and the aerial error element, and verify order and values
- [x] 2.2 Add ready error settings for three common inertial sensors, with the data sheet cited

## Proof of the scenarios

`sensors` is the folder `crates/rustaerial-dynamics/tests/sensors`.

| Scenario | Proof |
|---|---|
| Accelerometer at rest | `a_drone_at_rest_on_the_floor_feels_gravity_upwards` in `sensors/closed.rs`: within 1e-6 m/s² after 4 s on the floor, and within 0.02 with 32 bit |
| Same readings as MuJoCo | `a_recorded_flight_has_the_readings_of_mujoco` in `crates/rustaerial-format/tests/format/sensors.rs`: 47 sensors in a flight of 3.9 s with take-off, a gimbal at its limits, motors that stop, and a landing. Plain motors take the place of rotors in both. The numbers are from `flight.py`, which CI checks |
| Noise density | `over_an_hour_noise_has_the_stated_density` in `sensors/statistics.rs`, with three densities and three rates, in 64 and 32 bit |
| Delay | `a_step_input_appears_after_the_delay` in `sensors/timing.rs` |
| Same seed | `a_flight_with_the_same_seed_has_the_same_readings` in `crates/rustaerial-session/tests/sensors.rs`: recordings are equal after a reset, in a new session and with three threads, and differ with another seed |
| Sensor on an arm | `away_from_the_axis_an_accelerometer_feels_the_turn` in `sensors/places.rs`, within 1e-9 m/s² |
| GPS loss | `a_gps_that_fails_for_five_seconds_shows_no_new_position` in `crates/rustaerial-session/tests/sensors.rs`, with the other copy unharmed |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| True values of all kinds (1.1) | `all_sensors_show_what_mujoco_shows` in `sensors/truth.rs` and `sensors_are_those_of_mujoco` in `crates/rustaerial-format/tests/format/sensors.rs`; those that MuJoCo does not have in `sensors/closed.rs` and in `sensors_show_the_air_the_earth_and_the_drive` in `crates/rustaerial-sim/tests/simulation.rs` |
| Bias, scale, misalignment, range and resolution | `errors_act_one_after_the_other` and `a_misaligned_sensor_is_like_one_that_is_mounted_so` in `sensors/errors.rs` |
| Bias instability and drift (1.2) | `instability_and_drift_have_the_stated_allan_deviation` in `sensors/statistics.rs` |
| Rates and delays (1.2) | `rates_and_delays_are_those_of_mujoco` in `sensors/timing.rs`, and `a_sensor_measures_on_time_for_as_long_as_it_runs` there for 150,000 steps in 64 and 32 bit |
| Magnetic field (1.3) | `the_field_has_the_published_values` in `crates/rustaerial-flight/src/magnetic.rs` |
| Failures that freeze and bias | `sensors_fail_and_recover` in `sensors/timing.rs`, `a_sensor_can_freeze_or_get_a_larger_bias` in `crates/rustaerial-session/tests/sensors.rs` |
| Files (2.1, 2.2) | `crates/rustaerial-format/tests/format/sensors.rs`, and `values_of_the_sheets_become_si` and `readings_are_as_noisy_as_the_sheet_says` in `crates/rustaerial-format/src/aerial/parts.rs`. [The format](../../../docs/model-format.md#errors-of-sensors) cites the data sheets |
| Everything has a name, unit and description | `every_number_of_the_state_has_a_name` and `every_parameter_changes_the_compiled_model` in `crates/rustaerial-session/src/tests.rs`, `readings_have_names_units_and_descriptions` and `errors_are_parameters` in `crates/rustaerial-session/tests/sensors.rs` |
| The readings of all copies at once | `a_quantity_of_all_copies_becomes_a_table` in `crates/rustaerial-model/src/tests.rs` |
| Same result with any number of threads, after restoring and after a reset | `a_thousand_copies_do_not_depend_on_the_number_of_threads`, `a_restored_simulation_repeats_the_original` and `a_reset_starts_a_sensor_anew` in `crates/rustaerial-sim/tests/simulation.rs` |
| Stepping allocates nothing | `ten_thousand_steps_allocate_nothing` in `crates/rustaerial-sim/tests/allocation.rs` |

## Open

- Every step of a batch copies all readings that are on their way. A delay of 200 ms at 500 Hz makes a quadcopter up to 30 % slower, see [docs/benchmarks.md](../../../docs/benchmarks.md#with-sensors).
- A free body without sensors became about 4 to 5 % slower, and a quadcopter up to 4 %, see [docs/benchmarks.md](../../../docs/benchmarks.md#with-sensors). It should have cost nothing measurable.
- Noise in every step makes a quadcopter 2.5 to 2.7 times slower, which misses the speed target of the roadmap. Cheaper normal numbers, or fewer processes for the bias instability, could help.
- Readings below one are compared with a tolerance of 1e-6 itself instead of 1e-6 of their size, because a number that is zero except for rounding has no size.
- MuJoCo can measure one step late after some seconds, because it adds up its clock. The recorded flight has a step of 2^-9 s, for which this sum is exact.
- Only macOS on Apple silicon with Rust 1.101 was run. CI has to show Linux, Windows and the minimum Rust version.
