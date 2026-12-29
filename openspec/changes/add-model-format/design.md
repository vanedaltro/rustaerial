# Design

## Context

MuJoCo 4.2.0 refuses unknown elements and attributes, elements in a foreign namespace, unregistered plugins and processing instructions. It accepts custom text, including CDATA, and keeps it when it saves a file. This was tested, and `examples/quadrotor.xml` shows it.

## Goals / Non-Goals

**Goals:**

- Any file we write in portable form opens in MuJoCo.
- Loading reports all mistakes at once, not only the first.

**Non-Goals:**

- Writing JSBSim files, soft bodies, MuJoCo plugins.

## Decisions

- **Portable form by default: the aerial block as CDATA inside custom text.** A separate format would need every body twice. A namespace would be cleaner, but MuJoCo refuses it.
- **The aerial block is a single section that refers to MuJoCo elements by name.** Placing rotors inside `<body>` would read better, but then the two forms would have different structures.
- **A rotor that names an actuator replaces it and keeps the meaning of its control value,** so a policy can move between simulators.
- **Reading has two stages: XML to a description that keeps positions in the file, then description to compiled model.** All formats share the second stage, and converters work on the first.
- **`roxmltree` for reading,** because it keeps positions. Writing is our own and keeps the order of elements.
- **Unsupported MuJoCo elements give a warning, or an error in strict mode.** Unknown aerial elements are always errors, since they are ours.

## Risks / Trade-offs

- [MuJoCo's schema changes] → a test compares the support table with the schema printed by the pinned version.
- [Inertia from shapes differs in detail] → compared body by body with MuJoCo.

## Open Questions

- Whether the plain form should also be allowed as a separate file with its own root element, for models without MuJoCo.
