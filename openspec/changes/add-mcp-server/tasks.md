# Tasks

## 1. Server

- [x] 1.1 Implement the tools on the session layer, and verify each with the official MCP inspector. Inspector 2.21.0 called all 13 tools over HTTP, and `load_model` and the lists also over standard input and output
- [x] 1.2 Implement summaries, thinning and handles, and verify the size limit
- [x] 1.3 Implement file, time and memory limits, and verify that includes and links cannot leave the folders
- [x] 1.4 Implement optional local HTTP with a token, and verify refusals

## 2. Use

- [x] 2.1 Provide the schema and guides as resources, and verify that they match the program version
- [x] 2.2 Write ten test tasks, such as correcting a faulty quadcopter, and record how many an assistant solves. The [tasks](../../../examples/assistant-tasks/README.md) are there, and each check is tested with right and wrong answers. On 2026-12-31, an assistant (Claude) solved 10 of 10 with 56 calls. After some texts and tools were changed, another one solved 10 of 10 with 44 calls

## Proof of the scenarios

`tools`, `tools_limits`, `limits`, `http`, `resources`, `client` and `tasks` are in `crates/rustaerial-mcp/tests`, `mcp` and `mcp_tools` in `crates/rustaerial-cli/tests`. The last two run the program itself. `folders` is `crates/rustaerial-mcp/src/folders/tests.rs`, `work`, `state` and `answer` are the files of these names in `crates/rustaerial-mcp/src`. All were run on macOS.

| Scenario | Proof |
|---|---|
| Complete task | `the_hover_throttle_of_the_example_is_found_with_the_tools_alone` in `tools`: loads the model, reads the value, sets it and flies with it. The calls are written down in the test; an assistant found them in task 2.2 |
| Long recording | `a_hundred_thousand_rows_are_short_and_complete` in `tools`: summary, thinned curve, the way to a part, and that part in full |
| Include outside | `an_include_outside_is_refused_with_its_name` in `mcp`, `a_model_never_shows_a_file_outside` in `limits`: also meshes, textures, height fields and tables |
| Endless run | `an_endless_run_returns_what_it_has` in `tools`: marked as incomplete, and it can go on |
| HTTP without a token | `everybody_else_is_refused_before_anything_is_read` in `http`: no token, a wrong one, another host, any origin |
| Writing a model | `the_schema_is_that_of_this_program` in `resources` |

What the requirements and tasks say beyond their scenarios:

| Part | Proof |
|---|---|
| Load, check, change, run, read, draw and convert (*Tools*) | `values_are_found_and_changed`, `a_run_has_the_numbers_of_the_session`, `a_run_from_the_start_is_the_first_one_again`, `strict_refuses_what_only_has_a_warning`, `the_hover_control_can_be_used_as_its_answer_says`, `whole_numbers_can_be_written_with_a_point`, `a_faulty_model_is_corrected_from_the_errors`, `files_are_found`, `results_and_conversions_go_only_where_they_may` and `a_picture_is_drawn_or_the_answer_says_why_not` in `tools` |
| Numbers and files are those of the command line, to the last bit | All of `mcp_tools`, `a_model_is_checked_and_loaded_with_the_numbers_of_the_command_line` in `mcp` |
| Mistakes have the words of the command line | `mistakes_have_the_words_of_the_command_line` in `mcp`, `refusals_have_the_words_of_the_command_line` in `mcp_tools`, `wrong_arguments_are_named` and `senseless_requests_say_what_to_do` in `tools_limits` |
| Units (*Compact answers*) | `every_number_has_a_unit` in `tools_limits` |
| The size limit | `answers_are_short_for_the_largest_models` in `tools_limits`, `nothing_makes_an_answer_too_long` and `a_long_list_can_be_read_in_parts` in `answer`, `a_model_in_one_line_can_be_read_and_corrected` in `tools` |
| No peak is lost by thinning, and the short form of a curve is right | `no_peak_is_lost` in `crates/rustaerial-mcp/src/tools/results.rs`, `a_curve_says_what_its_rows_have` in `tools` |
| Text from files is marked data | `text_from_files_cannot_leave_the_marks_or_hide` in `answer`, task `08-strange-notes` in `tasks` |
| Links, `..`, complete paths and names of Windows (*File limits*) | `links_are_followed_only_inside`, `a_link_that_changes_at_the_same_moment_gains_nothing`, `files_outside_are_refused_without_a_look`, `names_with_a_meaning_on_windows_are_found` and `special_paths_of_windows_are_refused` in `folders`. The last one runs only on Windows |
| Nothing is replaced without being told | `files_are_changed_only_as_told` and `a_result_never_replaces_a_file_of_its_model` in `tools`, `results_and_converted_models_stay_inside` in `folders`, `a_file_that_is_protected_from_writing_stays` in `crates/rustaerial-session/tests/files.rs` |
| Memory (*Resource limits*) | `no_model_takes_more_memory_than_it_may` and `changes_need_memory_and_repeating_them_needs_no_more` in `limits`, `a_thing_that_grows_makes_the_others_go` in `state`, `answers_that_nobody_reads_do_not_pile_up` in `crates/rustaerial-mcp/src/stdio.rs`, `curves_have_a_limit` in `tools`, `large_things_make_room_too_and_the_last_one_is_always_kept` in `state`, `files_have_a_largest_size_alone_and_together` in `folders` |
| Cancelling and progress | `calls_can_be_cancelled_at_any_time` and `searches_and_changes_can_be_cancelled` in `limits`, `tools_that_can_take_long_ask_whether_to_stop` in `crates/rustaerial-mcp/src/tools/mod.rs`, `long_work_can_be_ended` in `crates/rustaerial-session/tests/values.rs`, `a_cancelled_run_leaves_the_model_usable` in `tools`, `a_run_says_how_far_it_is_until_it_is_cancelled` in `mcp` |
| No work goes on after the client | `a_client_that_disappears_ends_its_run` in `mcp`, `a_run_can_be_cancelled_or_left` and `a_client_without_a_session_uses_the_tools_and_can_leave` in `http`, `a_client_that_is_gone_leaves_no_work` in `work` |
| Rubbish does not end the server | `rubbish_and_long_lines_do_not_end_the_server` in `limits`, `rubbish_and_huge_requests_do_no_harm` in `http` |
| Only this computer (*Local by default*) | `only_this_computer_can_connect` and `the_number_of_clients_and_connections_is_limited`, `clients_that_never_read_do_not_keep_others_out` and `a_refusal_ends_the_connection` in `http` |
| The token is random and secret | `the_token_is_random_and_stays_in_its_file` in `http`, `over_http_it_says_where_it_is_but_not_the_token` and `http_needs_a_token_outside_of_the_folders` in `mcp`, `a_folder_is_known_by_its_other_name` in `folders`, only on macOS |
| Only the protocol is on standard output | `it_ends_with_its_client_and_keeps_standard_output_clean` in `mcp` |
| The guides are true (*Schema and guides*) | `the_first_model_flies_as_the_guide_says`, `mistakes_have_the_messages_of_the_guide`, `units_and_axes_are_as_the_guide_says`, `readings_begin_with_zero_as_the_guide_says` and `guides_name_only_what_exists` in `resources` |
| The checks of the ten tasks (2.2) | `checks_tell_right_answers_from_wrong_ones` in `tasks` |
| The script for a shell | `the_client_script_calls_tools_and_reads_resources` in `mcp` |

## For the owner

[docs/assistants.md](../../../docs/assistants.md) has the settings.

1. Connect your own assistant program to a folder with a copy of `examples`, and ask for the hover throttle of `quadrotor.xml`. Does it find the tools, and does it ask you before it writes files? No assistant program was set up here.
2. Let it make a drone of your own from a description, and look at it in the desktop app.
3. Are the limits right for you: 60 s for a call, 512 MiB for a model? They cannot be changed on the command line.

## Open

- CI has not run with this change. Linux, Windows and the minimum Rust version are unproven.
- On Windows, the file with the token has the rights of its folder. The program does not check them, and does not notice a disk that has two names.
- A time at which a curve crosses a value has to be found from the rows. A tool for this would come later.
- The settings of assistant programs in the guide are from their documentation, and were not tried.
- Time and memory limits are not exact, see [Not protected](design.md#not-protected).
- `import_cad`, `trim`, `linearize` and reading recordings from the disk come later.
