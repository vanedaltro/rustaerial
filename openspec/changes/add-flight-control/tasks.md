# Tasks

## 1. Components

- [x] 1.1 Implement gains, sums, switches, dead bands, kinematics, functions and distributors, and verify each against JSBSim
- [x] 1.2 Implement filters, integrators and controllers with all their methods, and verify each against JSBSim
- [x] 1.3 Implement actuators and sensor components with failures, and verify each against JSBSim. Two things cannot agree and are verified in another way: random noise, by its distribution, and the magnetic field, which is a newer one here, see [the design](design.md#numbers-that-differ-from-jsbsim-on-purpose)
- [x] 1.4 Implement waypoint and angle components, and verify each against JSBSim. Below about 1e-3 rad the component `angle` differs by up to 1.5e-8 rad, because JSBSim loses digits there

## 2. Systems

- [x] 2.1 Implement channels, rates and shared system files, and verify order and timing
- [x] 2.2 Fly the F450 under power and the c172x and f16 in a glide, each with its own control system, and record the largest differences. They are in [the design](design.md#flights-beside-jsbsim), with their causes
- [x] 2.3 Implement the multirotor parts and channel replacement, and verify decoupling and step responses

## Proof of the scenarios

`controls`, `controls_filters`, `controls_logic`, `controllers` and `jsbsim` are in `crates/rustaerial-session/tests`, `env::aircraft` is `crates/rustaerial-env/tests/env/aircraft.rs`, `sim::aircraft` is `crates/rustaerial-sim/tests/aircraft.rs`. The scripts are in `conformance/references` and need JSBSim 1.3.3. All were run on macOS.

| Scenario | Proof |
|---|---|
| Component tests | `controls_with_jsbsim.py`: each file in `conformance/jsbsim/controls` with steps, ramps and random signals, compared after every step within 1e-9. The largest difference is 2.1e-10, for filters |
| Slow channel | `a_slow_channel_runs_at_every_fourth_step` in `controls`, `channels_have_their_own_rate_and_switch` in `sim::aircraft`. `channels.xml` in the script above has channels at other rates |
| Stuck elevator | `an_actuator_that_is_stuck_does_not_move` in `controls`, while its aircraft goes on |
| Saturated actuator | `an_integral_stops_while_the_servo_is_at_its_end` in `controls_filters` |
| Six rotors | `six_rotors_are_mixed_from_their_places_alone` in `controllers`, in the simulation of `examples/hexarotor.xml` |
| Policy as pitch control | `a_policy_is_the_pitch_control_and_the_other_channels_go_on` in `env::aircraft`, `a_channel_can_be_replaced` in `controls`, `test_a_channel_of_a_control_system_is_replaced` and `test_a_policy_replaces_a_channel_of_an_aircraft` in `crates/rustaerial-python/tests` |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| All failures of actuators and sensors (1.3) | `controls_with_jsbsim.py` with `actuators.xml` and `b-sensors.xml`, `a_broken_sensor_shows_it` in `controls_filters` |
| Noise and the sensors of motion (1.3) | `noise_has_its_distribution` and `sensors_measure_the_flight` in `controls_filters` |
| Distributors, moving parts and waypoints (1.1, 1.4) | `a_distributor_leaves_alone_what_it_does_not_choose`, `flaps_take_their_time_and_go_on_from_where_they_are` and `a_waypoint_beyond_a_pole_stops_its_copy` in `controls_logic`, `every_way_is_found` in `crates/rustaerial-model/src/aircraft/control/logic/geodesic.rs` |
| The order, the first step and how late each value is seen (2.1) | `controls_with_jsbsim.py`, `control_systems_can_start_before_the_first_step` in `sim::aircraft` |
| Any timestep, also with delays in seconds | `controls_with_jsbsim.py` at 50 and 1,000 steps a second, each beside JSBSim that loaded the file at this step; `a_delay_lasts_as_long_with_another_timestep` in `controls_filters` |
| Electric engines with propellers (2.2) | `power_with_jsbsim.py`: 17 values of six kinds of engines, within 1e-3; `a_propeller_gets_as_fast_as_its_motor_can_turn_it` and `a_propeller_is_a_gyroscope` in `sim::aircraft` |
| The flights of F450, c172x, f16 and our courier (2.2) | `power_with_jsbsim.py`, with limits of 1 ft and 0.2 degrees, and a tenth of that with small steps; `a_flight_under_power_is_that_of_jsbsim` in `jsbsim` for the courier, without Python |
| Step responses of each level (2.3) | `each_level_reaches_what_it_is_told` and `an_attitude_is_held` in `controllers` |
| The controllers of learning environments stay the same (2.3) | One code for both. All five action levels of two vehicles gave the same bits before and after the move, in 32 and 64 bit. `crates/rustaerial-env/tests/env/control.rs` stays |
| Tilted rotors (2.3) | `tilted_rotors` in `crates/rustaerial-session/tests` |
| Loading ends | `many_controllers_do_not_take_long_and_can_be_stopped` in `crates/rustaerial-format/tests/format/memory.rs`, `delays_have_a_limit_of_their_own` in `crates/rustaerial-format/tests/format/jsbsim/controls.rs` |
| A step that fails changes nothing | `a_failed_step_gives_back_what_the_controller_changed` in `crates/rustaerial-sim/tests/controllers.rs` |
| Control values or hands instead of the controller | `control_values_from_outside_replace_a_controller` and `hands_come_before_the_controller_of_the_model` in `controllers` |
| Every channel can be replaced | `every_channel_has_a_switch` in `controls` |
| Copies, resets, saved moments and 32 bit | `copies_are_alike_and_a_reset_begins_anew` in `controls_filters` and `controls_logic`, `numbers_with_32_bits_are_enough` in `controls_filters`, `copies_with_controllers_are_alike` in `controllers`, `copies_with_control_systems_equal_single_runs` in `sim::aircraft` |
| No memory is allocated in a step | `crates/rustaerial-sim/tests/allocation.rs`, `crates/rustaerial-env/tests/allocation.rs` |
| Published aircraft load | `published_aircraft_have_no_mistakes_in_their_files` in `crates/rustaerial-format/tests/format/jsbsim/mod.rs`: all 59 |
| Mistakes in files | `controls.txt`, `controls-logic.txt`, `controls-filters.txt` and `engines.txt` in `crates/rustaerial-format/tests/jsbsim`, `controllers.txt` in `crates/rustaerial-format/tests/mistakes` |
| The names of `add-jsbsim-models` that this change brings | `with_jsbsim.py`: every name that JSBSim lists has a value here or names the change that brings it |
| Command line, server, terminal and desktop | `aircraft_of_jsbsim_fly_as_their_page_says` in `crates/rustaerial-cli/tests/tutorial.rs`, `a_model_with_a_controller_flies_where_it_is_told` in `crates/rustaerial-cli/tests/program.rs`, `an_aircraft_with_a_control_system_is_flown` in `crates/rustaerial-mcp/tests/tools.rs`, `an_aircraft_gets_commands` in `crates/rustaerial-tui/src/flight/tests.rs` and in `crates/rustaerial-live/src/document.rs`, where the desktop app changes values |

## For the owner

1. Open `examples/aircraft/courier/courier.xml` in the desktop app with the start `launch`, search for `hold/roll-rad`, and set it to 0.4. Is it easy to find what an aircraft can be told? Only tests without a window were run.
2. Open `examples/waypoint_drone.xml` and change `controller/pilot/x`. Are the default limits of 3 m/s and 0.6 rad right for a first flight?
3. The goal of 5 times JSBSim for the F450 is missed by far, see [the measurement](../../../docs/benchmarks.md#with-control-systems-and-electric-motors). Should that be a change of its own, or is the goal a wrong one for aircraft files?

## Open

- CI has not run with this change. Linux, Windows and the minimum Rust version are unproven there.
- The speed target of the F450.
- Fuel engines, and propellers whose blades turn, stay with `add-engine-library`.
- Left of the height of the courier is a hundredth of a foot that does not shrink with the step. Its cause was not followed.
