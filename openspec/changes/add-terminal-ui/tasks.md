# Tasks

## 1. Base

- [ ] 1.1 Compile Termite and gpui-component in one workspace on three platforms, and record the result. Built and run on macOS, and checked by the compiler for Linux and Windows, see the [design](design.md#trying-termite). CI has to run it there
- [x] 1.2 Implement the layout with values, plots and tree, and verify stored screens at two sizes
- [x] 1.3 Implement controls, and verify that results equal those of the command line

## 2. Views

- [ ] 2.1 Implement the line view and the image view, and check them in four terminals. Both are there and tested in terminals in memory. A person has to look at real ones, see [below](#for-the-owner)
- [x] 2.2 Implement attaching to a training, and verify that detaching does not disturb it
- [x] 2.3 Implement flying with an autopilot, and verify that it hovers, takes off and follows its keys with all examples

## Proof of the scenarios

`flight` is `crates/rustaerial-tui/src/flight/tests.rs`, `scene` is `crates/rustaerial-tui/src/scene.rs`, `terminal` and `trainings` are in `crates/rustaerial-cli/tests`, `watch` is `crates/rustaerial-watch/src/tests.rs`, and `python` is `crates/rustaerial-python/tests/test_broadcast.py`. `terminal` and `trainings` run the program itself in a pseudo terminal and read it through another emulator. All were run on macOS.

| Scenario | Proof |
|---|---|
| Small terminal | `a_small_terminal_shows_what_matters_most` and `screens_are_as_stored` in `flight`: attitude, height, all rotor speeds, battery and one plot in 80 by 24. `a_model_runs_pauses_and_ends` in `terminal` |
| Changed wind | `a_run_with_keys_is_the_same_as_without` in `flight`: pauses a run, sets 5 m/s, continues, and compares every number of the model with a session that did the same, to the last bit. `results_are_those_of_the_command_line` in `terminal`: the same against `rustaerial run` |
| Fallen drone | `one_key_lifts_what_has_fallen` in `terminal`. `one_key_hovers_from_the_start_and_from_the_ground` in `flight`: the four models in `examples`, whose height then stays within 5 cm for 5 s. `crates/rustaerial-session/tests/autopilot.rs`: within 5 cm of its place for 10 s, also when it is turned on at different moments of the fall |
| Motors that are off | `motors_that_are_off_are_told` in `flight` |
| Vehicle that cannot fly | `motors_that_are_off_are_told` in `flight`, `what_cannot_hover_says_why` in `autopilot.rs` |
| Plain terminal | `pictures_of_lines_are_as_stored` in `scene`: the vehicle and the floor, in Braille dots and in simple characters. `lines_are_where_the_camera_has_their_ends` in `crates/rustaerial-live/src/drawing/sketch.rs` |
| Detached | `a_training_goes_on_when_its_watcher_is_gone` in `trainings`: a closed window, `q` and Ctrl+C, and the training still makes steps. `a_training_is_the_same_with_and_without_watchers` in `watch`, and `test_a_policy_is_the_same_whoever_watches` in `python`, also with watchers that hang or are killed |
| Failure | `a_failure_can_be_read_after_the_end` in `terminal`: the settings of the terminal are as before, and the error stands below the command |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Recordings (requirement *Flight view*) | `a_recording_is_played_and_cannot_be_changed` in `flight`, `a_recording_is_looked_at_again` in `terminal` |
| Speeds change by steps, in the right direction (*Flying from the keyboard*) | `keys_change_the_speed_by_steps` in `flight`, `a_course_is_seen_from_the_vehicle` in `autopilot.rs` |
| Letting go, and a reset | `it_lets_go_and_a_reset_does_not` in `flight` |
| Recordings and trainings are not flown | `a_recording_is_played_and_cannot_be_changed` in `flight`, `a_training_cannot_be_flown` in `crates/rustaerial-tui/src/training/tests.rs` |
| The same picture on every processor (design) | `the_last_digits_do_not_change_a_picture` and `lines_go_to_the_border_without_gaps` in `crates/rustaerial-live/src/drawing/sketch.rs` |
| Chosen plots | `values_are_plotted_and_taken_away` in `flight` |
| Run, pause, step, reset and speed (*Control*) | `keys_run_pause_step_and_reset` and `the_speed_has_steps_and_limits` in `flight` |
| Mistakes have the words of the command line | `mistakes_are_said_as_on_the_command_line_and_change_nothing` in `flight` |
| The start that options ask for | `it_starts_as_the_options_say` in `terminal` |
| Every key is in the help, and none means two things | `the_help_has_every_key_and_fits` and `no_key_means_two_things` in `flight` |
| The mouse | `the_mouse_does_what_keys_do` in `flight`, `the_mouse_chooses_and_runs` in `terminal` |
| Images (*3D in a terminal*) | `kitty_gets_small_files_and_characters`, `iterm2_and_sixel_get_pictures_from_termite` and `a_terminal_without_a_name_is_asked` in `crates/rustaerial-tui/src/scene/image/in_a_terminal.rs`: what is sent, not how it looks |
| No graphics card | `a_problem_with_images_gives_lines` in `scene` |
| Speed, returns, lengths and one environment (*Training view*) | `screens_are_as_stored` and `an_environment_is_chosen_with_keys` in `crates/rustaerial-tui/src/training/tests.rs`, `a_training_is_found_watched_and_left_alone` in `trainings`, `every_episode_is_counted_once` in `watch` |
| A connection that ended is tried again | `a_watcher_that_was_stopped_attaches_again` in `trainings`, `one_with_too_many_watchers_is_seen_when_there_is_room` in `crates/rustaerial-tui/src/training/tests.rs` |
| Angles and speeds have the right names and units (*Flight view*) | `a_tilted_vehicle_has_its_angles_in_degrees` in `crates/rustaerial-tui/src/flight/status.rs` |
| Only the same user can watch | `nobody_else_can_open_the_folder` in `crates/rustaerial-watch/src/folder.rs`, `a_folder_that_others_can_open_is_refused` in `trainings`. Not on Windows, see [Open](#open) |
| A watcher can do no harm | `a_watcher_that_does_not_read_holds_up_nobody`, `rubbish_is_refused_and_disturbs_nobody` and `too_many_watchers_are_sent_away` in `watch`, `a_socket_with_a_full_queue_stays` in `crates/rustaerial-watch/src/folder.rs` |
| Restored after signals, a panic, Ctrl+Z and a closed window (*Restored terminal*) | The module `unix` in `terminal`, `a_panic_gives_the_terminal_back_and_can_be_read` in `crates/rustaerial-tui/src/show.rs` |
| No terminal, a small one, or few colours | `what_is_wrong_is_said_without_touching_the_terminal`, `a_small_terminal_says_so_and_can_grow`, `a_new_size_and_an_input_at_once_both_count` and `colours_are_as_many_as_the_terminal_has` in `terminal` |
| At most 30 pictures in a second, and little text (design) | `pictures_come_at_most_30_times_in_a_second` in `crates/rustaerial-tui/src/show.rs`, `little_is_sent_when_little_changes` in `terminal` |

## For the owner

Only a person can say whether these are right. [docs/terminal.md](../../../docs/terminal.md) has the keys.

1. Open `rustaerial tui examples/race.xml` in four terminals: Terminal of macOS, iTerm2, Kitty or Ghostty, and Windows Terminal (2.1). Is the picture an image where it should be, is it in its place, and does it go away at the end? Press `v` for lines, and make the window larger and smaller.
2. In the same ones, with a dark and a light background: can everything be read? Try `T`.
3. Over a slow SSH connection: are keys answered quickly while it runs?
4. Start a training with `--watch` and watch it with `rustaerial tui --training`. Do the numbers help you, and is something missing?
5. Watch a training as another user of the same machine. It has to fail.

## Open

- CI has failed once with this change, on Linux and Windows. What the logs show is fixed and was tried on macOS, for Apple and Intel processors, but CI has not run again. So Linux, Windows and the minimum Rust version are still unproven.
- On Windows, other users are kept out by the rights that Windows gives the local data of a user. The app does not check them.
- An environment is shown in samples, at most 30 in a second. A fast training flies through seconds of simulated time between two of them.
- Flying with sticks, at the levels for tilt and turn rates, is only in the desktop app, because most terminals do not say when a key is let go.
