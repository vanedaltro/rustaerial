# Design

## Context

The repository holds only plans. rustscape already has an `xtask` layout and a conformance crate that work well; they are copied and adapted, which also makes both projects easier to maintain.

## Goals / Non-Goals

**Goals:**

- A contributor runs one command and knows whether CI will pass.
- Every physics change can state its error against an independent program.

**Non-Goals:**

- Publishing crates, installers, a website.

## Decisions

- **MIT licence,** as in rustscape and robo-editor. JSBSim code (LGPL) may be read for ideas, but not copied or translated.
- **References run as separate Python processes with pinned versions.** Linking JSBSim would mix licences, and both projects publish ready wheels.
- **Reference results are stored as small files with the version and script that made them.** Tests then run without Python; a separate job makes them again and reports differences.
- **JSBSim's aircraft files are read from a checkout named by an environment variable.** They are LGPL and stay out of this repository.
- **Tolerances live beside each case, with a reason.** One global tolerance is either too loose or too tight.
- **Crates are created when a change needs them.** `rustaerial-math` and `rustaerial-model` are the exception: they start empty, to be filled by the next changes.

## Risks / Trade-offs

- [Reference programs change between versions] → pinned versions, updated on purpose.
- [Checks become slow] → independent checks run at the same time, and long comparisons have their own CI job.
