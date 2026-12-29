# Design

## Context

In JSBSim, every value is a property found by a path, and functions are trees walked at each step. Its source is LGPL: it may be read to understand the format and the behaviour, but not copied or translated. The schema files and running JSBSim help too.

## Goals / Non-Goals

**Goals:**

- The published aircraft load without changes.
- Faster than JSBSim on the same model.

**Non-Goals:**

- Control systems, fuel engines, gas cells and scripts, which have their own changes. Until then they are reported as not simulated.

## Decisions

- **Functions are compiled to a flat list of operations** over numbered slots. Unchanged parts are computed once per step. The list can later become GPU code.
- **Property names are resolved while loading.** Names that are built during a run are looked up in a slower table.
- **JSBSim names are a view on the internal SI values,** converted on access, so both naming systems always agree.
- **Tables hold their ends, as in JSBSim.** Smooth interpolation is an option, never the default.
- **Order of calculation and one-step delays follow JSBSim** in this mode, since results depend on them.
- **A JSBSim aircraft becomes one free body,** and its landing gear keeps the spring model. General contact can be added to it.

## Risks / Trade-offs

- [Undocumented behaviour] → found by experiments with small files or by reading the source, and written down with the test.
- [Accidental copying] → the steps in `docs/architecture.md` apply: read, write a note, then implement from the note.
