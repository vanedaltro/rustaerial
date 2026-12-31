# Design

## Context

Termite 1.0 has charts, tables, trees and images, with a choice of image protocols. In robo-editor, Termite and gpui-component needed separate workspaces because of tree-sitter. With the current versions they resolve and compile together, see [Trying Termite](#trying-termite).

## Goals / Non-Goals

**Goals:**

- Useful in 80 by 24 characters over a slow connection.

**Non-Goals:**

- Matching everything in the desktop app; editing model files.

## Decisions

- **Built on the session layer only,** so its operations equal those of the command line.
- **3D by the renderer as an image where the terminal can show one, otherwise as lines from characters.** The lines need no GPU.
- **Drawing is limited to 30 updates per second** and never holds up the simulation.
- **Attaching to a running training needs a local socket,** which the training opens only when asked. The [format](../../../crates/rustaerial-watch/src/lib.rs) is lines of JSON, so other programs can watch too.
- **An environment is shown like a flight.** Its state is loaded into a session that never steps (`Session::follow`), so panels, plots and the 3D view are those of the flight view.
- **`rustaerial tui` takes the options of a start** that `rustaerial run` has. A recording refuses them, because it is shown as it was made.
- **Small pictures for Kitty and Ghostty go to the terminal directly,** and not through Termite, which sends every picture in full size. Which terminal can show what is decided by its variables, or by asking for Sixel. `v` and `TERMITE_IMAGE_PROTOCOL` overrule that, so there is no option for it.
- **The renderer stays in without a feature.** `rustaerial render` needs it anyway, and it opens a graphics card only when there is an image to draw.
- **The app is a crate of its own, `rustaerial-tui`, in the workspace of the engine,** and `rustaerial tui` starts it. It does not share a workspace with the desktop app, which has had its own since `add-viewer`, so nobody waits for GPUI.
- **What both apps need is in `rustaerial-live`:** the open model with its threads, the timeline, plots, marks and camera. It was a part of the desktop app that knew no window. A second version of it would drift apart.
- **A screen is plain data.** It takes keys and gives characters, and knows no terminal. Tests compare it with stored screens at 80 by 24 and at 160 by 48.
- **Flying is by an autopilot, not by sticks.** Most terminals do not say when a key is let go, so a key that is held cannot be a stick. A key turns the autopilot on and off, and others change by steps what it shall do. It is `Session::hover`: the action level `velocity` of the environments, with speeds seen from the vehicle, and a take-off from the ground. It decides before every step, in the session, so a flight does not depend on how often the terminal draws.
- **The autopilot never begins by itself.** A model without control values falls, as with `rustaerial run`, and the first line says what to press.
- **Letting go and a reset are as in the desktop app:** the control values stay as they were, and a reset does not end the flight.
- **A line has one dot in each column or row, asked in the middle of the dot.** Before, dots were counted from where the line enters the picture. There the last digit decided whether they were in it, so macOS and Linux had other pictures.
- **Keys are tables,** from which the help and the last line are made. A test refuses a key with two meanings.
- **The colours of the terminal itself by default.** Termite cannot ask whether a terminal is light or dark, and with its own colours the app fits both. `--colours` and a key choose a dark or light look, if there are 256 colours or more.
- **Half of the time is left for the keys.** When a picture takes longer than a thirtieth of a second to send, the next waits for twice that time.
- **What Termite leaves to its programs is in `terminal.rs`:** the text of a panic waits until it can be read, signals end the app through its normal end, Ctrl+Z gives the shell back, and a terminal that goes away or takes no more text cannot hold the program.

## Trying Termite

`termite-tui` 1.0.0 without features, Rust 1.101, Apple M2 with 8 cores, on 2026-12-31. Other programs were running, so the times are rough. Size and start are those of the finished change, the build that of the trial.

| | Before | With the app |
|---|---|---|
| `cargo build --release -p rustaerial-cli` from nothing | 76 s, 436 s of processor time | 112 s, 628 s of processor time |
| Size of the program | 14.7 MB | 23.2 MB |
| `rustaerial check examples/quadrotor.xml`, median of 200, in turns | 8.3 ms | 8.8 ms |

- **Together with gpui-component:** it adds 15 crates to the lock file of `rustaerial-studio`, changes no version there, and `cargo check` passes. This was undone, because the desktop app does not need it.
- **Licences:** `cargo deny check` passes without a change to `deny.toml`, also with `portable-pty` and `vt100` for the tests.
- **Oldest Rust:** Termite asks for 1.88 and the engine for 1.99. CI builds with 1.99; here only 1.101 was at hand.
- **Linux and Windows:** `cargo clippy --target` passes for `x86_64-unknown-linux-gnu` and `x86_64-pc-windows-msvc`, with all tests, but nothing ran there. CI has to show that. The trial with gpui-component was on macOS alone.

What it lacks, and what the app does about it:

| Missing | Here |
|---|---|
| The text of a panic is written into the screen that is about to go away | A hook keeps it and the program prints it at the end |
| Signals, and Ctrl+Z | `signal-hook`, in a thread of the app |
| crossterm 0.29, which reads the input, forgets a key or a new size when both come at the same moment | Before each wait, the app compares the sizes and looks for unread input, and has the system tell of them again |
| When the terminal goes away, reading keys never returns | The input is replaced by an empty pipe |
| A level of 16 colours, and finding out how many there are | The app looks at `TERM` and `COLORTERM`, and uses only named colours below 256 |
| With less than all colours, no image is sent: Termite takes its own change of the colours below for something that covers it | The app chooses the nearest colours itself |
| Whether the terminal is light or dark | The colours of the terminal by default |
| With 256 colours, the muted colour of the dark palette has a contrast of 3.5, below the 4.5 of WCAG | The palettes with high contrast |

## What the checks cost

On the same machine, the new tests of the terminal app, of the program in a terminal and of watched trainings add about 40 s to `cargo xtask check`, besides building them. Of these, 18 s are for one test that waits until a training gives up a watcher. Those in Python add about 15 s to the workflow *Python*.

## Risks / Trade-offs

- [The program grows by half] → Termite has no features that leave out what is not used. If that matters, the app can become a feature of `rustaerial-cli`.
- [Termite and GPUI conflict in a later version] → they are built apart, so nothing breaks.
