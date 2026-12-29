# Design

## Context

A script names an aircraft, a starting state, and events with conditions and actions. JSBSim's published scripts are the best test of the whole system.

## Goals / Non-Goals

**Goals:**

- Published scripts run unchanged, with a table of differences.

**Non-Goals:**

- MATLAB, Julia and Unreal connections.

## Decisions

- **Scripts become session operations,** so they also work in the terminal app, the desktop app and MCP.
- **A `jsbsim` command accepts JSBSim's own options,** so existing calls keep working.
- **Sockets are off unless the file and the user both ask,** and are local by default. JSBSim's text interface has no protection.

## Risks / Trade-offs

- [Published scripts use every feature, so many small differences appear] → each is listed with its reason, and none is hidden.
