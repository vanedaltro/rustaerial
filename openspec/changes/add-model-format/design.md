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

None. Decided while implementing:

- **A file with `<aerial>` as its root is only a part of a model, never a model.** A MuJoCo file names it with `data="file:..."` or includes it. Rotors, batteries and drag refer to bodies, sites and actuators by name, and only the MuJoCo part has these, so such a file alone would have nothing to act on. Describing bodies there too would be the second format that the first decision avoids. A vehicle without MuJoCo is a plain file: `<mujoco>` with `<aerial>` inside.
- **Units stand behind the number, as in `diameter="10 inch"`.** A `unit` attribute, as JSBSim has it, fits elements with one number. Ours have several of different kinds. JSBSim parts keep theirs.
- **The units are a short table in `rustaerial-format`, not `rustscape-units`.** That crate also computes with expressions such as `kg*m^2/s`, which data sheets do not need, and as a git dependency it would keep this crate off crates.io. 25 names are enough here.
- **The schema is written from the table that the reader follows.** So the two cannot disagree in names, types and units. A test with `xmllint` checks that the schema never refuses what the reader accepts.
- **`atmosphere` and `wind` are refused until `add-atmosphere-and-wind`.** Nothing describes their attributes yet, and steady wind and density are in MuJoCo's `<option>` already.
