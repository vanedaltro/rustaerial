# Tasks

## 1. Files

- [x] 1.1 Read STL, OBJ and glTF, and verify size and part names with public files
- [x] 1.2 Try `rustscape-step` on 20 STEP files from several CAD programs, compare volumes with those the programs report, and list what is missing
- [x] 1.3 Connect the STEP reader with assemblies, names and colours, and verify volumes
- [ ] 1.4 Add what is missing in rustscape: [the list](rustscape-step.md#what-is-missing). It is another repository with work in progress, so nothing was changed there, and the import has a message for each case

## 2. Model

- [x] 2.1 Implement mass properties and mesh checks, and verify against closed forms
- [x] 2.2 Implement convex pieces, and verify limits and distances
- [x] 2.3 Implement suggestions for rotors and hinges from its frames and proposed joints, and verify on five public drones
- [x] 2.4 Draft drag areas, and compare them with published data for one drone

## 3. Interfaces

- [x] 3.1 Add `rustaerial import` with a settings file for repeated imports, and verify that a second run gives the same model
- [x] 3.2 Add the guided import to the app
- [ ] 3.3 Time a new user from STEP to hover

## Proof of the scenarios

`cad` is the folder `crates/rustaerial-cad/tests`, `program` is `crates/rustaerial-cli/tests/program.rs`, `app` is `crates/rustaerial-studio/src/importing/tests.rs`, and `window` is `crates/rustaerial-studio/tests/window.rs`. All were run on macOS.

| Scenario | Proof |
|---|---|
| STEP assembly | `a_step_assembly_has_its_parts` in `cad/import.rs`: names, places and exact masses of all 11 parts of the example, against the formulas of the script that draws it |
| Unknown surface | `an_unknown_surface_is_named_with_its_part` in `cad/import.rs`, and `an_import_says_what_is_wrong_and_what_to_do` in `program` |
| Known body | `a_cylinder_has_the_mass_of_its_formula` in `cad/geometry.rs` |
| Open mesh | `an_open_mesh_has_no_volume` in `cad/import.rs` |
| Limit | `a_frame_has_at_most_so_many_pieces` in `cad/import.rs`. The distance itself is compared with formulas in `the_error_of_a_torus_is_right` and measured again in `the_error_is_not_too_small`, both in `cad/geometry.rs`. For the whole vehicle: `a_vehicle_with_many_parts_has_few_shapes_for_contact` in `cad/import.rs` |
| Suggested rotors | `the_example_has_four_rotors_and_a_battery` in `cad/geometry.rs` |
| Complete path | `a_drawing_becomes_a_model_that_hovers` in `program`: from the STEP file with a weighed mass, a battery and a motor to a hover of 5 s, with the commands that a person types and no edit. `an_import_goes_as_its_page_says` in `crates/rustaerial-cli/tests/tutorial.rs` does the same with the commands of [docs/cad-import.md](../../../docs/cad-import.md) |
| Estimate shown | `drag_areas_are_those_of_the_shadow` in `cad/geometry.rs`, and the comment in the file in `a_drawing_becomes_a_model_that_hovers` in `program` |
| Corrected suggestion | `a_corrected_axis_is_in_the_model` in `app`: the engine reads the corrected axis from the model, and the command makes the same bytes of the same settings. `a_dropped_drawing_becomes_a_model` in `window` goes the whole way with a dropped file and types the axis with keys |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| The model is the same in MuJoCo (requirement *Model output*) | `mujoco_has_the_same_masses` in `cad/import.rs`: mass, centre and inertia of a model with a hinge, sensors and a camera, against MuJoCo 4.2.0. `cad/data/hanging.py` makes the numbers, compares the masses with formulas and lets it hover there |
| A second run gives the same model (3.1) | `an_import_can_be_repeated` in `program`, `saved_settings_repeat_the_import` and `a_second_import_gives_the_same` in `cad/import.rs`: to the last byte |
| The app and the command give the same | `agreeing_with_everything_is_the_same_as_the_command` in `app` |
| Size and unit (3.2) | `another_unit_changes_everything` in `app` |
| Rotors, hinges and sensors by hand (3.2) | `everything_can_be_marked_by_hand` in `app`, `things_can_be_put_at_a_part` in `cad/import.rs` |
| Mass, balance, motor and battery (3.2) | `masses_and_the_drive_are_typed_as_people_know_them` in `app`, `an_uneven_load_is_noted` in `cad/import.rs` |
| Long work can be stopped and blocks nothing (3.2) | `an_import_can_be_stopped_and_tells_when_it_is_ready` in `app`, `limits_and_cancelling_stop_the_reader` in `cad/import.rs` |
| Files are only replaced when asked | `files_are_only_replaced_after_a_question` in `app`, `an_import_can_be_repeated` in `program`. The drawing never is: `a_model_never_replaces_its_drawing` in `cad/import.rs` |
| Propellers of several parts, and two on one axis (2.3) | `cad/propellers.rs`: how many rotors, their direction and size, and inertia and mass against closed forms |
| Meshes that go through themselves (2.1) | `a_surface_that_goes_through_itself_is_noted` in `cad/meshes.rs` |
| Pieces leave holes open, and cover the part (2.2) | `a_tube_stays_open` in `cad/geometry.rs`, `a_hull_has_all_its_points_inside` in `crates/rustaerial-cad/src/collision/hull.rs` |
| Large or strange files take no large time or memory (1.1) | `limits_hold_for_triangles_too`, `copies_of_triangles_without_an_area_count_too`, `an_obj_file_reads_its_materials_once_and_only_so_many` and `long_names_of_an_obj_file_take_no_time` in `cad/meshes.rs`; `any_name_of_a_file_gives_a_model_that_loads` and `a_vehicle_that_is_too_small_is_refused_with_its_size` in `cad/import.rs` |
| Another folder while the model is made, and which notes are shown (3.2) | `another_folder_counts_while_the_model_is_made` and `notes_about_the_whole_vehicle_come_first` in `app` |
| Every part can be seen and clicked (3.2) | `the_view_turns_with_the_axes_and_knows_what_is_clicked` in `app` |

## For the owner

Only a person can say whether these are right:

1. Take somebody who has never seen this, give them [docs/cad-import.md](../../../docs/cad-import.md) and `examples/cad/quadcopter.step`, and measure the time until it hovers. The goal is ten minutes (3.3).
2. Import a drone of your own. Are the suggestions useful, and are the messages about what cannot be read understandable?
3. In the app: are the fields, colours and arrows clear, and do dropping a file and the two dialogs (open, folder of the model) work? They were tried in memory only, and the dialogs not at all.
4. The same on Linux and Windows.
5. Decide what of the [list for rustscape](rustscape-step.md#what-is-missing) is worth doing (1.4).

## Open

- CI has not run with this change. Linux, Windows and the minimum Rust version are unproven.
- `ct` and `cp` are those of usual propellers and not of the ones in the drawing, and the inertia of a rotor leaves out the bell of its motor. Both are said.
- Parts that overlap count twice where they do, and only copies at the same place are noticed. A surface that goes through itself is only said.
- Blades that are drawn one by one without a name that says propeller, or folded back, are not put together.
- `convex_hull` of the engine has the same weakness with corners that are almost, but not quite, on an axis. The import now avoids it for its own shapes, but other MuJoCo files with such meshes can still have a hull that is too small. That is beyond this change.
- The drag is an estimate that was compared with measurements of one drone only.
- The app cannot set measured drag, the closeness of contact shapes, limits, or the parts that a joint moves. The settings file can.
- A part that a hinge moves is not animated in the import.
