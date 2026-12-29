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

- **Our own wgpu renderer into a texture, copied to GPUI as an image.** It works everywhere. On macOS the surface can be shared later, if copying proves too slow.
- **The simulation runs on its own thread,** and the app shows the newest finished state. A slow drawing never slows the physics.
- **Metal-rough materials and one shadow-casting light.** This is clear enough, and MuJoCo materials map onto it.
- **Replay reads the same recordings as the command line,** so any run can be watched afterwards.
- **gpui-component for panels, tables and plots.**

## Risks / Trade-offs

- [Copying large images takes time] → measured in the first task; the fallback is a smaller internal size while moving.
- [GPUI changes often] → exact versions are pinned, and only this crate uses them.
