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
- **A change of a parameter compiles the model again.** The session keeps the description, changes it, checks it like a loaded one, and goes on with the same states. So everything that follows from a parameter is right, and a changed run equals one with a changed file, bit for bit. It takes about as long as compiling, so it is not for changes in every step. Only the mass of a body can differ between copies. The timestep, the seed and where a body begins can change only before the first step. The structure, such as which battery feeds a rotor, needs another file.
- **The start is a recipe, not a copy of the state.** It is the keyframe, the changes before the first step, and whether the rotors have settled. A reset repeats it with the present parameters. A rotor speed among the changes counts more than settling. Once a recording has its first row, the start stays until the recording is finished.
- **A path has one part for each name.** A `/`, `%` or `*` in a name is written like in a web address, as `%2F`. An element without a name is `@` and its number, counted from 0. The kind comes first, so a body and a joint can have the same name.
- **A missing name cannot be forgotten.** The list of parameters takes every part of the description apart without `..`, so a new field of the engine stops it from compiling. For the state, a test changes every number and looks for it.
- **Times are divided, not added up.** Row 7 of a 100 Hz recording is at 0.07 s. Adding up 35 steps of 2 ms gives 0.07000000000000005 s. A rate that needs no whole number of steps between two rows is refused, and the message names the nearest ones that fit. These have six digits, so a rate may be off by 0.001 %; the rows are on whole steps all the same. Rows between two steps would be invented numbers.
- **A refused run costs no file.** `check_run` says whether a run can begin, and the command line asks it before it opens the recording. An old recording is replaced by a new file and not emptied, because it can be a hard link to something else, such as the model.
- **A recording can be read at any time**, also after the program was killed. CSV goes to the system every 10 ms. Parquet needs a list at its end, which is written again after each part of at least 512 rows.
- **Parquet with the official `parquet` crate, without its default features.** Measured on an Apple M2 that was not idle, as a small program that writes one file:

  | Crate | More crates | Release build | Program | |
  |---|---|---|---|---|
  | none (hello world) | 0 | | 0.47 MB | |
  | `parquet` 60.3, no features | about 24 | 13 s | 1.37 MB | Maintained by Apache Arrow |
  | `parquet2` 0.17 | 5 | 2.9 s | 0.43 MB | Last release in 2023 |
  | `arrow2`, `polars-parquet` | over 45 | not built | | Bring a whole table library |

  An own writer of about 200 lines would also do, but the viewer and the MCP server will read recordings too, and then it needs a reader. There is no compression: it would add a C library or more crates.
  **Open:** `cargo xtask deny` refuses it so far. For WebAssembly only, it builds with `tiny-keccak`, whose licence CC0-1.0 is not on our list. On Linux, macOS and Windows that crate is not used, and the check passes when it looks at these alone. The owner has to choose: an exception for this one crate, a check of only the supported platforms, or an own writer.
- **Threads only where they gain.** The session estimates the work between two rows, or for a whole run, and uses all cores from about 0.25 ms on; see `docs/benchmarks.md`. The user can choose another number, and the summary says how many there were.
- **Exit codes: 0 success, 1 anything else, such as a file that exists, 2 wrong use, 3 a bad model, 4 a failed simulation.** 2 is what `clap` uses. One failed copy of many is enough for 4, and the result is printed all the same.
- **With `--json`, standard output is one JSON object, also after a mistake.** It then has `error` with its `kind`, a `message`, and for a model the `problems` with file, line, column, element and suggestion. Warnings and messages for people always go to standard error.
- **`clap` without its colours**, so a file, a script and any terminal get the same text.
- **`inspect` says how to hover.** It looks for one control value that, given to all actuators, keeps the vehicle still for a step, and shows it as options for `run`. If there is none, it shows nothing. That is also so for actuators with an activation, whose force changes after that step. Finding different values for each actuator is trimming, which `add-trim-and-linearization` brings.
- **`convert` writes only what it has proved.** The result is loaded from its new place first, and must compile to the same model. So a new file that no longer finds its meshes is refused. Blocks in several files can only be changed in place, because one new file could not hold them.
- **Stopping with Ctrl-C needs no code**, because a recording can be read at any time.
- **`bench` measures like `cargo bench -p rustaerial-sim`**, but any model file. It takes the settings of the machine from the system, without another dependency.

## Risks / Trade-offs

- [The session layer grows into a second engine] → it may only call the public facade.
- [All cores are not always the fastest choice when other programs use them] → the user can set the number; results stay the same.
