# Design

## Context

Four interfaces are planned. If each talks to the engine directly, they will differ in what they can do and in their mistakes.

## Goals / Non-Goals

**Goals:**

- Each command is a thin layer over one session operation.
- Output that scripts can read.

**Non-Goals:**

- The terminal app and MCP server, which have their own changes; JSBSim scripts.

## Decisions

- **Session operations are plain data in and out.** The command line prints them, MCP sends them, and tests call them directly.
- **`clap` for arguments, and `--json` on every command** for scripts.
- **Values are named by paths** such as `body/chassis/position` or `rotor/front_left/speed`. JSBSim's names join them in `add-jsbsim-models`.
- **Commands: `check`, `run`, `convert`, `inspect`, `bench`.** Later changes add `trim`, `linearize`, `import`, `tui`, `mcp` and `view`.

## Risks / Trade-offs

- [The session layer grows into a second engine] → it may only call the public facade.
