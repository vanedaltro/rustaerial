# Tasks

## 1. Wind

- [x] 1.1 Implement steady wind, profiles and gusts, and verify against closed forms and JSBSim
- [x] 1.2 Implement the turbulence models, and verify strength and spectrum
- [x] 1.3 Implement downbursts and wind files, and verify with a known field
- [x] 1.4 Apply wind at each rotor and aerodynamic part, and verify the rolling moment

## 2. Air

- [x] 2.1 Implement offsets, gradients and humidity, and verify against JSBSim
- [x] 2.2 Add wind to randomisation and to the overlays of the desktop app

## Proof of the scenarios

`air`, `gust`, `turbulence`, `strength`, `filter`, `downburst` and `field` are the tests of these files in `crates/rustaerial-flight/src/air`, `weather` is `crates/rustaerial-flight/src/weather.rs`. All were run on macOS.

| Scenario | Proof |
|---|---|
| Hot day | `other_days_match_jsbsim` in `weather`: densities of JSBSim on many days from -4 to 80 km, within 1e-5 at 1,000 m. `air_with_jsbsim.py` asks both programs at the same moment |
| Wind with height | `profiles_follow_their_closed_forms` in `crates/rustaerial-model/src/air/tests.rs`, `a_rotor_feels_the_wind_at_its_height` in `air` |
| Same gust | `conformance/references/air_cases/gusts.py`, run by `air_with_jsbsim.py` in the job `reference programs` of CI: every step of gusts in all axes, within 1e-9, also with durations that are no whole number of steps. `a_gust_follows_its_closed_form` and `a_gust_that_was_called_ends_before_the_step_that_is_too_long` in `gust` need no JSBSim |
| Spectrum | `dryden_has_the_strength_of_the_specification`, `dryden_has_the_spectrum_of_the_specification` and the same for `von_karman` in `turbulence`, `von_karman_follows_the_specification_over_two_decades` in `filter` without random numbers |
| Hover | `turbulence_goes_on_without_airspeed` in `turbulence`, `turbulence_reaches_a_drone_that_hovers` in `crates/rustaerial-sim/tests/air_turbulence.rs` |
| Crossing | `who_crosses_it_meets_three_winds` in `downburst` |
| Edge of a jet | `a_jet_at_one_side_rolls_the_drone` in `crates/rustaerial-session/tests/air_fields.rs` |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Wind at each rotor, drag area, ellipsoid and airspeed sensor (1.4) | `a_rotor_feels_the_wind_at_its_height`, `drag_and_the_simple_fluid_feel_the_wind_at_their_height` and `an_airspeed_sensor_feels_the_wind_at_its_height` in `air` |
| The rolling moment of an aircraft with tables (1.4) | `a_jet_under_one_wing_rolls_an_aircraft` in `air_fields`: sign and size of the turning, and nothing in wind that is the same everywhere |
| Wind in the randomisation (2.2) | `outdoors` and `everything_is_spread_as_the_task_says` in `crates/rustaerial-env/tests/env`: times, sides and strength, any number of threads, models with and without the elements. `test_wind_turbulence_and_gusts` in `crates/rustaerial-python/tests/test_batch.py` |
| A documented example of it (2.2) | `examples/wind.toml`, in `all_tasks_run_and_do_not_depend_on_threads`. [The guide](../../../docs/learning.md#wind-in-training) has what was measured |
| Wind in the overlays of the app and of pictures (2.2) | `wind_that_differs_has_an_arrow_at_each_rotor` and `wind_and_contacts_point_where_they_push` in `crates/rustaerial-live/src/marks.rs`, `a_picture_is_drawn_as_the_model_is_at_that_moment` in `crates/rustaerial-cli/tests/program.rs` |
| Wind that changes during a flight | `crates/rustaerial-session/tests/schedule.rs`, `the_wind_can_change_during_a_run` in `program`, `the_wind_changes_during_a_flight` in `crates/rustaerial-mcp/tests/tools.rs`, `test_wind_changes_during_a_flight` in `crates/rustaerial-python/tests/test_simulation.py` |
| Gradients of temperature and pressure, and humidity | `other_days_match_jsbsim`, `humidity_becomes_vapour_and_back` in `weather`, `copies_can_have_different_weather` in `air_fields`, `the_pressure_grows_along_its_gradient` in `air` |
| Density and viscosity by the altitude | `an_atmosphere_makes_the_density_follow_the_altitude` and `an_atmosphere_makes_the_viscosity_follow_the_altitude` in `air` |
| Turbulence of its own for each vehicle | `each_vehicle_has_its_own_turbulence` in `turbulence` |
| Axes, duration and direction of gusts | `a_gust_keeps_the_axes_of_its_start`, `a_gust_can_have_the_axes_of_a_compass`, `a_gust_can_wait_for_somebody_and_come_again` in `gust` |
| JSBSim's other turbulence | `culp_has_a_rhythm_and_spikes` in `turbulence`, `air_cases/turbulence.py` for strength and spectrum |
| Downbursts with position, size and strength | `it_has_the_speed_that_was_asked_for` and `no_air_gets_lost` in `downburst`, `a_downburst_can_be_moved_and_changed` in `air_fields` |
| Wind from a file | `a_known_field_is_found_again` and `the_last_places_belong_to_the_grid` in `field`, `a_wind_field_comes_from_a_file` in `air_fields`, `a_wind_field_asks_for_its_memory_first` in `crates/rustaerial-format/tests/format/air_fields.rs` |
| The code in the guides | `test_the_code_in_the_guides_runs` in `crates/rustaerial-python/tests/test_package.py`, for `docs/wind.md` and `docs/learning.md` |
| A model without all of this keeps its results | `uniform_wind_is_that_of_the_state` in `air`, `a_model_without_them_keeps_nothing` in `air_turbulence`, and all stored results of other tests, which did not change |
| Nothing is allocated while stepping | `ten_thousand_steps_allocate_nothing` in `crates/rustaerial-sim/tests/allocation.rs` |

## For the owner

1. Open a model with a `<wind>` and a `<turbulence>` in the desktop app and press `4`. Can you read the wind from the arrows? Only pictures and tests were looked at, not the window.
2. Fly by hand in `wind_speed="5 m/s"` and `"15 m/s"`. Does it feel like wind?

## Open

- CI has not run with this change. Linux, Windows and the minimum Rust version are unproven.
- The specification of this change says that a drone that hovers uses the wind speed. Nothing measured tells how fast turbulence changes for it.
- A policy was trained in the wind with one seed only, and it is not published.
- An aircraft with tables does not feel wind that differs between its wing and its tail.
