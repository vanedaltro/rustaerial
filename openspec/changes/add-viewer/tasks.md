# Tasks

## 1. Renderer

- [ ] 1.1 Measure copying images into GPUI at three sizes on macOS, Windows and Linux, and record the decision
  - macOS is measured, and the decision is made for all three. Windows and Linux are open, see [For the owner](#for-the-owner)
- [x] 1.2 Implement shapes, meshes, height fields, materials, lights and shadows, and verify against stored pictures
- [x] 1.3 Implement drawing without a window, and verify in CI
  - Implemented, and the jobs are written. CI has not run yet
- [x] 1.4 Implement depth and segmentation for many cameras, and verify distances

## 2. App

- [ ] 2.1 Implement the window with 3D view, camera movement, model tree and selection, and check it on three platforms
  - Implemented and tested on macOS. Linux and Windows wait for CI and for a person
- [x] 2.2 Implement run controls, time bar and recordings, and verify that results are unchanged
- [x] 2.3 Implement plots, value search and parameter changes, and verify them on the example
- [x] 2.4 Implement arrows, trails and the other overlays, and verify each with a stored picture
- [ ] 2.5 Implement gamepad and keyboard flying, and try it by hand
  - Implemented, and tested with sticks and keys that a program moves. Nobody has flown it yet

## Proof of the scenarios

`render` is the folder `crates/rustaerial-render/tests/render`, `studio` is `crates/rustaerial-studio`, and `window` is `crates/rustaerial-studio/tests/window.rs`, which has the whole window in memory, with simulated mouse and keys. All were run on macOS.

| Scenario | Proof |
|---|---|
| Reference pictures | `scenes_look_as_they_did` in `render/stored.rs`: three scenes with all shapes, meshes, terrain, textures and lights. At most 1 % of the pixels may differ by more than 6 of 255. Textures are mixed without anisotropy there, because each card has its own way for that. CI compares the same files on Linux and Windows |
| Server | `a_picture_is_drawn_as_the_model_is_at_that_moment` in `crates/rustaerial-cli/tests/program.rs`, where the program finds no display. That a machine has none at all is only so in CI |
| Depth of a wall | `a_wall_is_as_far_away_as_it_is` in `render/places.rs`, and `every_copy_measures_its_own_wall` in `render/copies.rs`: within 1 mm for 100 copies with 3 cameras each |
| Going back | `dragging_the_time_bar_back_shows_that_moment_everywhere` in `studio/src/document.rs`: picture, plots and numbers. `dragging_the_time_bar_shows_that_moment` in `window`, with the mouse |
| Thrust arrows | `a_hovering_drone_has_four_equal_arrows_at_its_rotors` in `studio/src/marks.rs`: places within 1 mm, and each a quarter of the weight. `arrows_are_in_the_picture_where_the_rotors_are` there finds them in the drawn picture, and `forces_and_more_are_shown_on_request` in `window` switches them on with a key |
| Plot | `a_curve_follows_the_simulation` in `studio/src/plots.rs`: the curve of a rotor speed has the values of the run |
| Gamepad | `the_sticks_of_a_gamepad_fly_the_vehicle` in `window`: at the level of turn rates, sticks that a program moves roll and turn the drone. `every_stick_does_what_it_should_at_every_level` in `studio/src/flying.rs` has all directions. The driver of a real gamepad is not in it |
| Same recording | `a_recording_is_the_same_with_and_without_the_app` in `studio/src/document.rs`: the same bytes, while the camera turns, plots change and earlier moments are shown |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Shapes, terrain and textures lie where MuJoCo draws them (1.2) | `the_same_shapes_are_at_the_same_places_and_distances` and `pictures_lie_on_shapes_as_in_mujoco` in `render/mujoco.rs`, with pictures by MuJoCo that `views.py` makes and checks |
| Outlines and distances in closed form (1.2) | `shapes_have_their_outline_and_depth` and `a_plane_without_end_reaches_the_horizon` in `render/places.rs` |
| Light, colours and shadows (1.2) | `render/colors.rs`, against written formulas |
| Cameras and lights that follow bodies | `cameras_and_lights_move_as_in_mujoco` in `crates/rustaerial-render/src/world.rs`, with numbers by `cameras.py` |
| Many cameras and copies (1.4) | `a_camera_among_many_sees_what_it_sees_alone` and `a_camera_far_away_changes_no_shadow_of_another` in `render/copies.rs` |
| Impossible requests, a lost card and broken scenes are explained | `render/errors.rs`, and the tests in `crates/rustaerial-render/src/renderer.rs` |
| Copying a state for the next picture allocates nothing | `crates/rustaerial-render/tests/allocation.rs` |
| The same picture with and without a window | `the_picture_is_that_of_the_renderer` in `window`: within 2 of 255 |
| Camera and selection (2.1) | `studio/src/orbit.rs`, `what_is_picked_is_what_is_seen` in `studio/src/pick.rs`, `the_mouse_chooses_and_turns` in `window` |
| Everything can be reached with keys (2.1) | `tab_reaches_everything` in `window` |
| Pause, single steps and speed (2.2) | `studio/src/simulation.rs` |
| Recordings are shown like runs, and damaged ones explained (2.2) | `a_recording_is_shown_like_a_run` in `studio/src/document.rs`, `crates/rustaerial-session/tests/replay.rs`, `a_dropped_recording_is_shown` in `window`. After an edit of the model: `a_recording_of_an_edited_model_opens_both` there. A full disk: `a_recording_that_cannot_be_finished_is_not_lost_in_silence` in `studio/src/document.rs`, on Linux and macOS |
| A long run stays visible (2.2) | `crates/rustaerial-session/tests/history.rs` |
| Search and changes (2.3) | `values_are_found_and_changed_and_mistakes_are_said` in `studio/src/document.rs`, `values_are_found_and_changed_with_keys` in `window` |
| Forces, torques, wind and contacts are true (2.4) | `crates/rustaerial-session/tests/loads.rs`: together they explain how a drone moves and turns, measured from its places alone, and contacts carry the weight of a box |
| Torques, rotor speeds, wind, contacts, centres of mass, frames and trails (2.4) | `torques_and_arcs_say_how_rotors_turn`, `wind_and_contacts_point_where_they_push` and `centres_frames_and_trails_follow_the_vehicle` in `studio/src/marks.rs` |
| Each kind of overlay is drawn (2.4) | `overlays_look_as_they_did` in `render/stored.rs`: a stored picture each for arrows, lines, trails, axes, points and a highlight. Everything of 2.4 is made of these. At most 5 % of the pixels that an overlay changes may differ, and `a_missing_part_is_noticed` shows that no single part can be absent. `each_axis_has_its_colour_and_direction`, `arrows_and_lines_are_where_they_should_be` and `a_line_towards_the_camera_is_equally_wide_everywhere` in `render/places.rs` calculate the places |
| Flying with keys (2.5) | `keys_fly_the_vehicle` in `window` |
| No display or graphics card | `studio/tests/start.rs`, on Linux in CI. In the running app: `a_missing_card_is_an_error_and_not_the_end` in `studio/src/drawing.rs` |

## For the owner

Only a person can say whether these are right:

1. Fly with a gamepad, and with the keyboard: `rustaerial-studio examples/race.xml`, then `T` and Space. Do the sticks do what you expect, are the dead zone and the speeds pleasant, and does unplugging the gamepad let the drone hover?
2. Look at the app while it runs: scrolling and pinching, resizing the window and its parts, the menus, both themes, a second display.
3. Open, drop and record files with the dialogs of the system.
4. The same on Linux (Wayland and X11) and on Windows.
5. Measure the copying of pictures there: `cargo run --release --example copying` in `crates/rustaerial-studio`, on Windows with `-- --window`. The table is in [the design](design.md#copying-pictures-into-gpui).
6. Try a screen reader. The buttons have names, but nobody listened to them.

## Open

- CI draws with the drivers in software of Linux (llvmpipe) and Windows (WARP), and opens the app there. The stored pictures, made on an Apple M2, stay within 1 % on both. No graphics card other than Apple's was tried.
- WARP crashes when several threads draw, so renderers take turns there. A rare end of the tests on Windows with exit code 2173 was seen three times before that, only with the checks of DirectX, and not in 448 runs since; its cause is not proven.
- On Windows, the tests of the whole window say that they test nothing, because GPUI cannot draw there without a window. CI opens the real one for some seconds.
- What a file can have and is not drawn is in [MuJoCo support](../../../docs/mjcf-support.md#what-is-drawn): one shadow, no mirrors, no normal maps, no KTX files, only straight cameras. The app says so when it opens such a model.
- The images of `Renderer::draw_copies` are not yet an observation of the learning environments, and the app shows only copy 0.
- Recordings from the app always have about 100 rows per second.
- How smooth very large models and very long runs are was not measured.
