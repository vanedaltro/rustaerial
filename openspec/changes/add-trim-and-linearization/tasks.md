# Tasks

## 1. Analysis

- [x] 1.1 Implement the trim solver with limits and preferences, and verify hover, cruise, climb and turn
- [x] 1.2 Implement JSBSim's trim modes, and verify against JSBSim for the F450 and two gliding aircraft; powered aircraft follow with `add-engine-library`
- [x] 1.3 Implement linear models, and verify against closed forms and JSBSim
- [x] 1.4 Implement sweeps in batches, and verify the corridor of a simple VTOL against a direct calculation

## 2. Access

- [x] 2.1 Add commands, Python functions and MCP tools, and verify that all give the same numbers. A start from a trim works in `run`, `render`, `inspect`, `bench` and both apps
- [x] 2.2 Add trimmed starting states to the learning tasks: the term `start_trim`

## Proof of the scenarios

`quadcopter`, `aircraft`, `joints`, `modes`, `trim_tilt_rotor`, `linear`, `linear_memory`, `search`, `sweep`, `request` and `allocation` are in `crates/rustaerial-analysis/tests`, `session` is `crates/rustaerial-session/tests/analysis.rs`, `cli`, `mcp_tools`, `program` and `tutorial` are in `crates/rustaerial-cli/tests` (`cli` is `analysis.rs`), `tools`, `tools_limits`, `client` and `limits` in `crates/rustaerial-mcp/tests`, `trims` is `crates/rustaerial-env/tests/env/trims.rs`, `python` is `crates/rustaerial-python/tests/test_analysis.py`. The scripts are in `conformance/references`. CI runs them with JSBSim 1.3.3 and its published aircraft.

| Scenario | Proof |
|---|---|
| Glide | `trim_with_jsbsim.py`, case *the c172x glides at 80 knots with its engine off*: the largest difference is 1.9e-6 of the range, and the script allows 1e-4. Our own sailplane and the sgs126 too |
| Hover | `hovers_without_acceleration` in `quadcopter` |
| Too slow | `too_slow_a_flight_says_what_is_missing` in `aircraft`, `too_slow_for_its_wing_names_what_is_in_the_way` in `modes`, `the_nearest_state_is_not_worse_than_one_within_limits` and `too_fast_a_flight_names_the_throttle` in `search`, `names_the_limit_that_is_in_the_way` in `quadcopter`, `what_cannot_fly_is_said` in `cli` |
| Tilt-rotor | `no_other_tilt_needs_less_power_at_half_the_transition_speed` in `trim_tilt_rotor`, and for turns `no_tilt_makes_a_turn_cheaper_than_the_one_that_is_found` in `search` |
| Known modes | `linear_with_jsbsim.py`, cases *the c172x at 70, 80 and 100 knots without its engine*: 8.1e-6 from a linear model of the accelerations of JSBSim, 0.5 % from its own linearisation |
| Transition corridor | `a_quadplane_has_the_corridor_of_its_balance` in `sweep` |
| Export | `a_linear_model_goes_into_a_file_for_matlab` in `cli` reads what the command writes as the format says; neither MATLAB nor Octave was run. `linear_with_jsbsim.py` and `test_a_linear_model` in `python` read the other kind with NumPy, and `steady_flights_and_linear_models_are_the_same` in `mcp_tools` has the files of the command |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Cruise, climb and turn (1.1) | `leans_against_wind_and_into_a_cruise` and `a_turn_has_the_bank_of_its_rate` in `quadcopter`, `flies_from_the_hover_to_the_wing` in `trim_tilt_rotor`, `a_multirotor_hovers_flies_and_turns_by_names` in `request` |
| The simulation stays in the flight | `a_simulation_stays_in_the_hover_in_both_precisions` in `quadcopter`, `a_trimmed_vehicle_stays_as_it_is` in `session` |
| Searches that begin far away, or again | `a_flight_that_needs_a_throttle_far_from_the_start_is_found`, `a_search_does_not_depend_on_the_one_before` and `what_falls_stands_on_the_thin_table_below_it` in `search` |
| Loads on ropes | `a_load_that_still_falls_is_reported` in `search` |
| Names of numbers | `a_number_has_one_value_whatever_its_name` and `modes_need_one_value_for_what_they_keep` in `request` |
| Autopilots, filters and integrals | `an_aircraft_with_an_autopilot_is_steady_with_and_without_it` in `aircraft`, `a_start_has_all_that_an_autopilot_remembers` in `session` |
| Modes of JSBSim (1.2) | All of `modes`; `trim_with_jsbsim.py` runs the trim of JSBSim beside ours |
| Linear models (1.3) | All of `linear` against closed forms, all of `linear_memory`. `speeding_up_a_controlled_motor_turns_the_body` in `linear` compares with the simulation |
| Sweeps (1.4) | `a_map_is_the_same_with_any_number_of_threads` and `a_region_behind_points_that_fail_is_found` in `sweep` |
| All give the same numbers (2.1) | `steady_flights_and_linear_models_are_the_same` in `mcp_tools` compares the command line with the tools, to the last bit. `the_numbers_are_those_that_python_has_to_give` in `cli` and `test_the_numbers_are_those_of_the_command_line` in `python` compare both with the same file, within 1e-6 because processors differ |
| A start from a trim | `a_start_in_a_file_is_the_same_start` and `wrong_starts_are_refused` in `session`, `a_run_begins_with_the_start_of_a_trim` and `a_picture_shows_the_start_of_a_trim` in `cli`, `a_model_begins_in_a_steady_flight` in `tools`, `a_model_opens_in_a_steady_flight` in `crates/rustaerial-live/src/document.rs`, `test_a_hover_stays_where_it_is` in `python` |
| Limits and cancelling | `an_analysis_ends_after_the_time_of_a_call` in `tools`, `calls_can_be_cancelled_at_any_time` in `limits`, `an_analysis_ends_when_it_is_told_to` in `session`, `test_ctrl_c_ends_a_sweep` in `python` |
| Nothing is replaced without being told | `starts_and_results_replace_only_what_they_may` in `cli` |
| Trimmed starts of episodes (2.2) | `a_tilt_rotor_begins_in_the_cruise_and_stays_in_it`, `an_aircraft_begins_in_its_glide`, `starts_repeat_and_do_not_depend_on_the_threads`, `several_vehicles_and_other_terms_go_together`, `several_vehicles_keep_what_their_actuators_remember`, `the_controllers_begin_with_what_the_vehicle_does` and `mistakes_are_explained` in `trims`, `test_episodes_begin_in_a_cruise` in `python` |
| No cost in the step | `steps_and_resets_allocate_nothing` in `crates/rustaerial-env/tests/allocation.rs`; the term has no part in the step |
| The guide is true | `steady_flights_are_found_as_their_page_says` in `tutorial`, `the_tool_call_of_the_guide_works` in `mcp_tools`, `test_the_code_in_the_guides_runs` in `test_package.py` |
