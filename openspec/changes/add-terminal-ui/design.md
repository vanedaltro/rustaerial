# Design

## Context

Termite 1.0 has charts, tables, trees and images, with a choice of image protocols. In robo-editor, Termite and gpui-component needed separate workspaces because of tree-sitter. With the current versions they resolve together, which has not yet been compiled.

## Goals / Non-Goals

**Goals:**

- Useful in 80 by 24 characters over a slow connection.

**Non-Goals:**

- Matching everything in the desktop app; editing model files.

## Decisions

- **Built on the session layer only,** so its operations equal those of the command line.
- **3D by the renderer as an image where the terminal can show one, otherwise as lines from characters.** The lines need no GPU.
- **Drawing is limited to 30 updates per second** and never holds up the simulation.
- **Attaching to a running training needs a local socket,** which the training opens only when asked.

## Risks / Trade-offs

- [Termite and GPUI conflict when built together] → checked by the first task; the fallback is a separate workspace for the program, as in robo-editor.
