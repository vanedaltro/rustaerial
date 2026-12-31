# Design

## Context

GPUI 0.3 draws interfaces, not 3D scenes. It shows a foreign GPU surface only on macOS and iOS; on other systems images go through `paint_image`. robo-editor already shows its 3D world that way.

## Goals / Non-Goals

**Goals:**

- 60 images per second at 1920 by 1080 on an integrated GPU for a typical scene.
- The same picture with and without a window.

**Non-Goals:**

- Photorealism, editing shapes, a browser version.

## Decisions

- **Our own wgpu renderer into a texture, copied to GPUI as an image.** It works everywhere, and copying is fast enough on macOS (below), so sharing the surface there is not planned.
- **The simulation runs on its own thread,** and the app shows the newest finished state. A slow drawing never slows the physics.
- **Metal-rough materials and one shadow-casting light.** This is clear enough, and MuJoCo materials map onto it.
- **Replay reads the same recordings as the command line,** so any run can be watched afterwards.
- **gpui-component for panels, tables and plots.**

- **The app has a workspace and a lock file of its own,** in `crates/rustaerial-studio`, left out of the other one. `cargo xtask check` and CI run the same five checks on it. See the measurements.
- **Pictures from the command line are an operation of the session,** `Session::render`, behind the feature `render`, so that the Python package does not bring a renderer.
- **Exact versions:** `gpui` and `gpui_platform` 0.3.0, `gpui-component` 1.2.0, `wgpu` 31.0.1, which GPUI uses on Linux too. GPUI compiles its Metal shaders when the program starts, so nobody needs Xcode.
- **The window sets the pace.** The next picture is begun when the window took the last one, so a hidden window costs no drawing.
- **Depth is reversed and has no far end,** `near / distance` in 32 bits, and everything is drawn relative to the camera. A wall is right to a millimetre at 2 m, and a drone far from the origin does not shake.
- **Pictures are compared with three things.** Stored ones of our own, on every platform: at most 1 % of the pixels may differ by more than 6 of 255 steps, because cards treat edges differently. Of what lies on top, such as arrows, at most 5 % of the pixels that it changes, because it is small; a test takes away each part in turn and makes sure that this is noticed. MuJoCo's segmentation and depth of the same scenes: every pixel that is not at an edge has the same shape, within 3 mm and a third of the slope to the next pixel. And formulas, for light.
- **MuJoCo's renderer gives the meaning, not the exact colours.** Textures lie on shapes as there, and lights have the same directions, cones and attenuation. But light is added up in linear amounts, so the shades differ. What we leave out is told by `World::left_out`, and the session passes it on as warnings.
- **Transparent shapes have no depth, no number and no shadow.** A camera that measures distance looks through a window. MuJoCo counts them.
- **Many cameras share one large picture,** at most 2048 pixels wide, and one shadow map with a part for each camera, so that a card gets few large tasks. The results are flat arrays with the order copy, camera, row, column.
- **A shadow fades out at the edge of the shadow map.** The map covers the surroundings of the camera, so that near shadows are sharp. Without the fade, a piece of a far shadow lay on the ground.
- **Textures of a model are limited to 1 GiB together,** checked before any memory is taken, because a few letters in a file can ask for any size.

The app:

- **What it does is plain Rust, and the window only shows it.** A `Document` is an open model with its run, plots and choices, and has no GPUI in it. So nearly everything is tested without a window, on Windows too. The rest is tested in a window that GPUI draws into memory.
- **Going back uses full states.** The session keeps one every 10 ms of simulated time, within 256 MiB. When that is full, every second one goes and the distance doubles, so the whole run can be seen, only coarser. The present is passed on separately and is always exact. Simulating again from the start would take as long as the run, and need every order of the user again.
- **A recording has only numbers and needs its model file.** The two are opened together, or the recording after the model. Storing the model in it would change a format that others read. If the model file was edited since it was opened, both are opened again, because the recording would move the old shapes.
- **Flying is an operation of the session,** with the action levels and controllers of `rustaerial-env`: speed, tilt and turn rates. Position is left out, because two sticks cannot give it well. The dead zone of a stick is round, and behind it the sticks begin at zero.
- **The simulation thread keeps its own pace.** Orders in between do not change how fast time goes, and the window says so when the machine is too slow.
- **A model opens paused,** so that nobody misses the start.
- **Picking is a ray against the shapes of the scene,** not a second picture with numbers. It needs no graphics card and no wait. A test compares it with what the renderer draws, pixel by pixel.
- **Forces are calculated again for the moment that is shown,** by `Reader::loads` in the session, on a copy of the state and with the stages of the engine. A run that nobody watches pays nothing, and an earlier moment has its own forces. A recording has no full state, so it only shows centres of mass, frames and trails.
- **Lengths of arrows are true and their scale is fixed** when a model is opened: a round number, chosen so that the rotors of a hovering vehicle have arrows of a good size. The view names it. A scale that adapts would hide that a force grows.
- **What is not shown:** the weight, because it never changes, and the forces that joints pass on, because the engine does not calculate them for each body.
- **Gamepads by `gilrs`,** which knows most of them on all three systems. It has a thread of its own, because some systems only tell the thread that asked. On Linux it needs `libudev-dev` to build.
- **When GPUI cannot open a window, the app says why and ends with 1.** On some systems GPUI panics then. Until the window is there, a panic is told as an error like others.

## Measurements

### Copying pictures into GPUI

`cargo run --release --example copying` in `crates/rustaerial-studio`, with `-- --window` for a real window. The scene is `examples/race.xml`, with four samples per pixel and shadows. Milliseconds, median / 95th percentile of 100 frames after 20 that are not counted.

Apple M2, macOS 26, in a window on a display with 60 Hz, 31 December 2026, while other programs were using the machine:

| Size | Draw and read back | Copy to GPUI | Between frames |
|---|---|---|---|
| 1280 x 720 | 2.09 / 2.43 | 0.53 / 0.62 | 16.67 / 16.94 |
| 1920 x 1080 | 3.62 / 3.75 | 1.19 / 1.31 | 16.67 / 16.87 |
| 3840 x 2160 | 12.24 / 12.71 | 4.74 / 4.96 | 17.47 / 18.65 |

The first column includes reading the picture back into memory, the second making GPUI's image from it and painting it. Decision: pictures are copied. At 1920 by 1080 both together take 5 ms, less than a third of a frame. Only at 3840 by 2160 there is no time left at 60 Hz; there a smaller picture while moving is the fallback.

Windows and Linux are **not measured yet**. The same command does it; on Windows it needs `--window`.

### Building

`cargo build --workspace --all-targets` from nothing on the same busy Mac, so that the processor time says more than the real time:

| What | Real time | Processor time | Target folder |
|---|---|---|---|
| Engine, before this change | 137 s | 694 s | 3.2 GB |
| `rustaerial-render` with `wgpu`, in addition | 51 s | 274 s | 1.0 GB |
| App in the same workspace, in addition | 255 s | 1329 s | 4.9 GB |

The app would have made every full build of the engine more than twice as long. In its own workspace, without debug symbols of dependencies, the program takes 153 s, 903 s of processor time and 1.6 GB from nothing, including the engine.

`cargo xtask check` from an empty target folder, with debug symbols off as in CI, took 513 s on the same Mac at the end of this change. The checks of the app were 296 s of that, and those of the engine with the renderer 217 s. With everything built, all twelve take about two minutes. CI has not run yet; its runners are slower, so the job may take 90 minutes instead of 45 before it is stopped.

### Drawing

[The benchmarks](../../../docs/benchmarks.md#drawing) have the speed of large pictures and of many small ones.

## Risks / Trade-offs

- [Copying large images takes time] → measured in the first task, so far on macOS; the fallback is a smaller internal size while moving.
- [GPUI changes often] → exact versions are pinned, and only this crate uses them.
- [Tests that draw on Windows cannot open GPUI's window in memory] → the logic and the renderer are tested there, and CI opens the real window for some seconds.
- [Seven crates below GPUI have other licences than the rest] → the owner approved each of them in `deny.toml`, for that crate alone.
