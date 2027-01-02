# Tasks

## 1. Language

- [ ] 1.1 Implement properties with both naming systems, and verify units for every name that JSBSim's catalogue lists for four aircraft. Both systems work, and no name has a wrong unit. But of the 754 names for `c172x` only 398 exist here, of 820 for `f16` 453, of 644 for `737` 314, and of 458 for `ball` 253. The script says for each other name which change brings it or that only a function of the file uses it, so this stays open until those are done. With `add-flight-control` it is 511 of 764 names for `c172x`, 552 of 824 for `f16`, 356 of 644 for `737` and 257 of 458 for `ball`
- [x] 1.2 Implement and compile functions, and verify each operation against JSBSim
- [x] 1.3 Implement tables, and verify inside, at and beyond the edges

## 2. Aircraft

- [x] 2.1 Implement file loading and initial conditions, and verify that all published aircraft load. All 59 of version 2 do; `blank` is of version 1, which JSBSim refuses too
- [x] 2.2 Implement mass balance, and verify mass, centre and inertia against JSBSim
- [x] 2.3 Implement the aerodynamic axes, and verify against JSBSim at 1,000 random flight states for four aircraft
- [x] 2.4 Implement landing gear and external reactions, and verify standing, rolling and braking

## 3. Results

- [x] 3.1 Verify glides of three aircraft, and record the [tolerances](design.md#glides-conversion-and-speed)
- [x] 3.2 Implement conversion, and verify that flights are unchanged
- [x] 3.3 Compare speed with JSBSim, and [publish it](../../../docs/benchmarks.md#aircraft-beside-jsbsim)

## Proof of the scenarios

The scripts are in `conformance/references`, and CI runs them with JSBSim 1.3.3 and its published aircraft. `jsbsim::` is `crates/rustaerial-format/tests/format/jsbsim`, and the texts of mistakes are beside it in `crates/rustaerial-format/tests/jsbsim`. `session` is `crates/rustaerial-session/tests`, and `sim` is `crates/rustaerial-sim/tests`.

| Scenario | Proof |
|---|---|
| Every operation | `aerodynamics_with_jsbsim.py`: each at 1,000 random inputs within 1e-12, and the random ones by their distribution |
| Outside the table | `aerodynamics_with_jsbsim.py`: tables of one, two and three dimensions inside, at their rows and beyond them |
| Mixed systems | `jsbsim::mistakes_have_a_line_and_say_what_to_do`, "Axes that do not fit together" in `aerodynamics.txt` |
| Winged drone | `the_lift_of_a_winged_drone_acts_at_its_reference_point` in `session/aerodynamics.rs` |
| Standing aircraft | `ground_with_jsbsim.py`: height and pitch of `c172x`, `c310`, `T37` and `pa28` after 60 s, and that they stay where they are. `an_aircraft_stands_still_on_its_springs` in `sim/aircraft.rs` without JSBSim |
| Parachute | `a_parachute_slows_along_the_path` in `sim/aircraft.rs`. `ground_with_jsbsim.py` compares it |
| All published aircraft | `jsbsim::published_aircraft_have_no_mistakes_in_their_files`, where `RUSTAERIAL_JSBSIM` names the checkout. What is not simulated is a warning that names its change |
| Glide | `glide_with_jsbsim.py`: `c172x`, `c310`, `sgs126` and our sailplane. `a_glide_of_a_minute_is_that_of_jsbsim` in `session/jsbsim.rs` compares the sailplane with a stored flight of JSBSim |
| Calibrated airspeed | `ground_with_jsbsim.py`: every published file with initial conditions and our own, within 1e-6. `an_aircraft_begins_with_the_initial_conditions_that_are_asked_for` in `session/aircraft.rs` |
| Converted aircraft | `a_converted_aircraft_flies_as_before` in `session/jsbsim.rs`: all values of 20 s are equal to the last bit. `jsbsim::convert::published_aircraft_can_be_converted`: all 59, with each of their starts |
| Two names for a height | `both_names_of_a_height_describe_the_same` in `session/aircraft.rs` |
| Unknown property | `jsbsim::mistakes_have_a_line_and_say_what_to_do`, in `mistakes.txt` and `aerodynamics.txt` |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Names and units (1.1) | `with_jsbsim.py`: every name that JSBSim lists for our own aircraft and four published ones |
| Mass, centre and inertia (2.2) | `ground_with_jsbsim.py`, `jsbsim::ground::masses_and_tanks_add_up` |
| 1,000 random flight states (2.3) | `aerodynamics_with_jsbsim.py`: our own aircraft in all axes, and five published ones |
| Rolling, braking and sliding (2.4) | `ground_with_jsbsim.py` |
| Both versions of initial conditions | `ground_with_jsbsim.py`, `jsbsim::ground::starts_do_what_the_file_says` and `a_start_that_is_wrong_says_where` |
| The command line | `an_aircraft_of_jsbsim_is_checked_flown_and_converted` in `crates/rustaerial-cli/tests/program.rs`, and `aircraft_of_jsbsim_fly_as_their_page_says` in `tutorial.rs`, which runs the guide |
| The MCP server | `crates/rustaerial-cli/tests/mcp_tools.rs` |
| Python | `test_an_aircraft_of_jsbsim` in `crates/rustaerial-python/tests/test_simulation.py`, `test_the_code_in_the_guides_runs` in `test_package.py` |
| No memory while stepping, and equal batches | `sim/allocation.rs`, `copies_equal_single_runs_that_stop_in_between` and `aircraft_on_wheels_equal_single_runs_that_stop_in_between` in `sim/aircraft.rs` |
| Broken files do no harm | The model `converted` and those of JSBSim in `crates/rustaerial-format/tests/fuzz` |
| Small files cannot ask for much memory or time | `memory_is_asked_for_before_it_is_taken` in `crates/rustaerial-format/tests/format/memory.rs`, `templates_cannot_ask_for_endless_work`, `all_uses_of_a_template_share_its_tables` and `a_name_can_be_very_long` in `jsbsim::aerodynamics`, `jsbsim::a_file_is_read_once_for_all_parts_that_name_it` |
| Workspaces that other aircraft used | `a_workspace_does_not_keep_the_numbers_of_another_aircraft` in `sim/aircraft.rs` |

## For the owner

1. Open `examples/aircraft/sailplane/sailplane.xml` in the desktop app. Is the sketch of wing, tail and wheels good enough to see how it flies? Only its picture from `rustaerial render` was looked at.
2. Aircraft of JSBSim fly with Runge-Kutta 4, which is exact enough but not faster than JSBSim. Is that the right default, or is speed worth more?

## Open

- CI has not run with this change. Linux, Windows and the minimum Rust version are unproven.
- The names of later changes (1.1).
- The glides hold near the equator. At 47 degrees north the turning Earth alone makes 0.16 degrees of heading in a minute, see [the note](../../../docs/notes/jsbsim-step.md). `add-planet-model` can close this.
- The `f16` and F450 of the release need `add-flight-control`.
- Two operations that rotate a vector are close to their limit: 8.3e-13 and 9.8e-13 of 1e-12, where large parts cancel. This was measured on macOS. The mathematics library of Linux rounds differently, so CI has to show whether they stay below it.
- A free body with Euler takes 1.1 % more instructions than before, because a step also asks whether there is an aircraft. Whether that is measurable as time is open: the machine was too busy.
- Smooth interpolation and tables from CSV files, which the parity table names as improvements.
