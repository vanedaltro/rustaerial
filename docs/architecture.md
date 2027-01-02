# Architecture

## Flow

```mermaid
graph LR
  M[MuJoCo XML with aerial block] --> D[Model description]
  J[JSBSim XML] --> D
  U[URDF and CAD] --> D
  D --> C[Compiled model]
  C --> S[Simulation, one or many]
  S --> CPU[CPU backend]
  S --> GPU[GPU backend]
  S --> SES[Session]
  SES --> CLI[Command line]
  SES --> TUI[Terminal app]
  SES --> MCP[MCP server]
  SES --> APP[Desktop app]
  S --> PY[Python and RL environments]
  SES --> PY
  S --> AP[PX4 and ArduPilot]
```

Every format meets at the model description. A JSBSim aerodynamic table can therefore act on a body from a MuJoCo file.

Everything a person or an assistant can do goes through the session layer, so the four interfaces offer the same operations and cannot drift apart.

## Crates

| Crate | Role | May depend on |
|---|---|---|
| `rustaerial-math` | Spatial algebra, frames, units, the number type | none |
| `rustaerial-model` | Model description, compiled model, properties, and the scene around it: sites, shapes, cameras | math |
| `rustaerial-format` | Reads and writes MJCF, the aerial block, JSBSim and URDF | model, dynamics for damping that a file gives relative to the inertia, flight for the air in which an aircraft of JSBSim starts, sim to find out whether the rotors of a `controller` can carry its vehicle |
| `rustaerial-dynamics` | Bodies, joints, contact, integration, sensors and their errors | model |
| `rustaerial-flight` | Atmosphere, aerodynamics, propulsion, control systems, and what sensors measure of the air | model |
| `rustaerial-sim` | Stepping, batches, the backend interface, the CPU backend, and the controllers for vehicles with rotors | dynamics, flight |
| `rustaerial-gpu` | GPU backend | sim |
| `rustaerial-analysis` | Trim, linearisation, sweeps | sim, dynamics, flight |
| `rustaerial-env` | Learning tasks, rewards, randomisation | sim, dynamics, flight, analysis for episodes that begin in a steady flight |
| `rustaerial-cad` | From CAD files to models: STEP and meshes, mass properties, convex pieces, suggestions | format, math |
| `rustaerial-render` | Draws a scene into an image, without a window | model, dynamics for the poses of bodies |
| `rustaerial-bridge` | PX4, ArduPilot, FlightGear | sim |
| `rustaerial` | Public facade | all engine crates |
| `rustaerial-session` | Commands shared by all interfaces: running, values, recordings, the moments of a run, flying by hand and with an autopilot | facade with env, and behind features `render` and `cad` |
| `rustaerial-watch` | Lets other programs of the same user watch a training: a local socket, its format, and the reader of it | env, model and math |
| `rustaerial-live` | What the apps for the desktop and the terminal share: an open model that is simulated while a person looks at it, with its threads, plots and camera. It knows no window and no terminal | session with `render`, render, cad, model and math |
| `rustaerial-tui` | The terminal app | live, session, watch and math |
| `rustaerial-mcp` | The [server for assistants](assistants.md): tools, guides, limits, and the only way to files that it may use | session with `render`, format |
| `rustaerial-cli` | The program `rustaerial`: command line, starts the terminal app and the MCP server | session, tui, mcp |
| `rustaerial-studio` | Desktop app, in a workspace of its own inside its folder | live, session, render, cad, model and math |
| `rustaerial-python` | Python package | facade, session, watch |
| `rustaerial-conformance`, `xtask` | Comparisons with other simulators, checks (not published) | engine crates, whose inner parts they compare |

Physics crates never depend on a file format or an interface.

## Main decisions

| Decision | Choice | Reason |
|---|---|---|
| Model language | MuJoCo XML plus one `<aerial>` block | People already have MuJoCo files and tools. See [model format](model-format.md). |
| Where aerial data lives | Inside `<custom><text>`, or as a plain element | MuJoCo refuses unknown elements but keeps custom text. Verified with MuJoCo 4.2.0. |
| Body dynamics | Joint coordinates, articulated-body algorithm | A drone with an arm needs it, and a free body is its simplest case. |
| One physics, two fidelities | Flat local frame by default, rotating ellipsoidal Earth as an option | Learning needs speed and 32-bit floats; long flights need the Earth. |
| Numbers | Code generic over 32 and 64 bit; 64 bit by default, 32 bit for batches | Accuracy where it is compared, speed where it is trained. |
| Batches | Same model, many states, stored field by field in blocks of 8 copies | Fits processor vector units and GPUs, and threads can work on different blocks. |
| Threads | `rayon-core` | Starting threads for each call costs more than a step of a small batch. |
| Command line | `clap` without its colours; text for people, or JSON for programs with `--json` | The output is the same in every terminal, file and script. |
| Recordings | CSV and Parquet, with the official `parquet` crate without its features | Maintained, and it can read files too. It adds about 24 crates and 0.9 MB. |
| Rotors | Speeds are solved once per step, by backward Euler, before all other forces | Small rotors react much faster than a step of 2 ms. Between, the speed changes evenly, so a rotor gives its body exactly the momentum that it loses. |
| Random numbers | Philox4x32-10, from seed, copy, step and purpose | The result does not depend on the order of threads, and a GPU can compute it too. |
| Contact | Soft convex contact with MuJoCo's parameters | MJCF files carry `solref` and `solimp`, which must keep their meaning. |
| Contacts in memory | A list of all pairs that can touch, made once by the builder. A copy stores only the start of the solver and three numbers: what touched first, how many contacts had no room, and in how many steps the solver did not finish; the contacts themselves are in the memory of a thread, which has room for a fixed number | Contacts follow from the state, so thousands of copies need no memory for them. See the design of `add-contact`. |
| Sensors | A true value, then one chain of errors for all kinds. True values are taken at the start of a step with every integrator, as in MuJoCo, and written when the step has succeeded | Files keep their meaning, and a reading and its age are the same whatever integrates. A step that fails changes no sensor. |
| True values | A sensor that MuJoCo has too means the same as there. Those of air and planet come from a stage in `rustaerial-flight` | A file shows the same numbers in both programs, and the dynamics know neither air nor planet. |
| Place on Earth | One optional `Place` in the options: latitude, longitude, altitude, heading and year. The magnetic field is that of the World Magnetic Model at the start, with its gradient | The world stays flat, and a step costs a few multiplications. A year for which the model does not hold is refused. |
| Time of a sensor | Rates and delays never change the step. A measurement is made by the first step at or after its time, and arrives with the first step at least the delay later. The times are fractions of whole numbers of steps | MuJoCo's rule for `interval` and `delay`; no step has to end between two others. |
| Noise of sensors | Density and bias instability as in IEEE Std 952; the instability is a sum of four processes with time constants from 1 to 1000 s | A sum of a few numbers for each axis can run on a GPU; exact 1/f noise needs the whole past. |
| A step of learning environments | One call does everything for a copy on one thread: several engine steps, observations, rewards, ends, and the start of the next episode. Whole-batch terms of a caller split it in two | The copy stays in the fastest memory, and threads are woken once or twice for each action. |
| Automatic reset | In the same call as the end, in the next, or by the caller, as Gymnasium has them. The last observation is always kept, and an end and the time limit are never reported together | Learning values the last state differently in the two cases. |
| Random numbers of episodes | From seed, copy, episode and purpose. An episode begins at engine step `episode * 2^32`, so the engine's own numbers follow the same rule | An episode does not depend on how long others were, and can be repeated alone. |
| Wind and air | One function gives velocity, density and the rest at a place and time. Uniform wind is a flag that keeps the old path; what turbulence and gusts remember is a flat list in each state, which changes once in a step | Every force and sensor sees the same air, a model without these parts pays nothing and keeps its results, and a GPU can read the lists. |
| How copies differ | Every state has a `Variation`: a wind, and factors for density, rotors, batteries, drag areas and delays of sensors. Masses and faults of sensors have their own places | Copies share one model, so a thousand different drones need little memory. A factor of one is exactly the model. |
| Randomised values | Each has a least and a largest value. Mass scales inertia too, and inertia is changed by how the mass is spread along each axis | No draw is impossible, and a term can check all of them before the first step. |
| Controllers for rotors | The same code for the action levels of learning and for the element `controller`. Position, velocity, attitude and turn rate, each using the next. Gains come from mass, inertia, rotor layout and the measured delay of the rotors, by fixed ratios; a task can replace them. Observers learn what the model does not know | Another vehicle flies without tuning, and gains mean the same for all sizes. |
| Too much for the rotors | Roll and pitch come first, then thrust as near as they allow, then yaw with what is left | A vehicle rather sinks or turns about its own axis than falls over. |
| Contact in a task | Whether a vehicle touched the world or another vehicle during an action, and how fast they met, from the contacts of every engine step | A short touch between two actions is not missed, and both vehicles are told the same. |
| Contact and sensors in a task | A task can choose whether contact acts, is only noticed or is left out, and can leave out the sensors of its model | The tasks that end at a touch and see the true state need neither, and are up to twice as fast. |
| Training | Programs in `training/`, outside of the package, with a PPO that others maintain. Their results are plain numbers that NumPy can fly | We have no learning algorithm to keep, and a saved policy does not depend on a library or its version. |
| Terms of a task | Found by name in lists. Their settings are read by one reader, which knows the defaults and prints the complete task | A task needs no Rust, and what a policy was trained with is written down in full. |
| Control systems of aircraft | One flat list of operations for all channels, run once at the end of a step. What they remember is in the numbers of the state | Outputs hold for the whole next step with every integrator, and saving, batches and resets need nothing of their own. A GPU can run a list, but no tree. |
| Sensors in a session | Readings, bias, failures and all errors are values with a path, like everything else. What decides how much a copy remembers, such as a delay, can change only at the start | One way to read, search, record and change. For learning, the readings of all copies are one array in blocks of 8, or a plain table by `BatchState::write_table`. |
| GPU | WebGPU compute through `wgpu`, with physics in WGSL, after a measured trial | Runs on Apple, NVIDIA and AMD, and the renderer already needs `wgpu`. The price is a second version of the physics, tested against the CPU. |
| Desktop | GPUI and gpui-component; 3D drawn by our own wgpu renderer | GPUI has no 3D. The same renderer makes camera images without a window. |
| Getting 3D into GPUI | Copy the image to GPUI everywhere | GPUI 0.3 takes foreign surfaces only on macOS and iOS. On an Apple M2, drawing and copying 1920 by 1080 pixels takes 5 ms of the 16.7 ms of a frame, so sharing would gain little. See the design of `add-viewer`. |
| Workspace of the desktop app | Its own `Cargo.toml` and `Cargo.lock`, with the same checks | GPUI brings about 600 crates, which take longer to build than the engine. |
| Threads of the apps | One simulates, one draws the newest state, and one has the window or the terminal | Neither a slow picture, a hidden window nor a slow connection changes or slows a flight. |
| Going back in time | The session keeps full states, every 10 ms of simulated time and in at most 256 MiB; when that is full, every second one goes. Pictures, plots and numbers are only made from such copies | The whole run can be seen again without computing it again, and nobody who looks can change it. |
| Recordings in the app | Only numbers, shown with the model file that made them | The file stays the same as that of the command line. |
| Flying by hand | An operation of the session, with the action levels of `rustaerial-env` and the controllers of `rustaerial-sim` | A person, a policy and later the other interfaces fly the same vehicle in the same way. |
| Forces for people | Calculated again from the state that is shown, by `Reader::loads`, with the stages of the engine itself | The arrows are what the engine uses, and a run that nobody watches pays nothing. A recording has too little for them. |
| Pictures from the command line | An operation of the session, behind a feature | The Python package shares the session and does not need a renderer. |
| Terminal | [Termite](https://github.com/vanedaltro/termite) 1.0 (`termite-tui`) | Has the charts, tables and images this needs. It adds about 8.5 MB to the program, with the app itself, and 0.5 ms to its start. |
| Watching a training | A local socket that the training opens only when asked, with lines of JSON. The state of an environment is loaded into a session that never steps, by `Session::follow` | Nothing can reach it over a network, other programs can read it, and a policy that learns looks the same as a flight. The training only leaves copies for another thread, so it waits for nobody. |
| Colours in the terminal | Those that the terminal has for its own text, unless somebody chooses a dark or light look | Nobody can ask every terminal whether it is light or dark, and these fit both. |
| MCP | `rmcp`, the official Rust SDK; `hyper` carries its HTTP | Maintained with the protocol. |
| STEP files | `rustscape-step` | Reads assemblies and gives exact masses, in Rust alone. OpenCASCADE would add a large C++ library. Tried with 63 files, see [what it lacks](../openspec/changes/add-cad-import/rustscape-step.md). It adds 8 crates and about 0.7 MB. |
| Import | Functions with plain data between them: file, assembly, suggestions, settings, plan, files. The command and the app only fill in the same settings | Both give the same model, a guess has its reason until somebody agrees, and an import can be repeated. The Python package does not have it, because it is about files and not about flying. |
| Python | PyO3, arrays shared without copying | Learning libraries live in Python. Use without a task goes through the session, so names and rules are those of the command line. |
| Python wheels | The stable interface (abi3) from Python 3.11, built by maturin | One wheel for each platform fits all later versions. 3.11 is the first with the buffer protocol in it, through which arrays are shared, so no binding to NumPy is needed. |
| Shared arrays | The arrays of a batch never move, and each array in Python keeps the batch. Only actions and commands are for writing. Results are read-only for NumPy, and what the simulator continues from is shared as a copy | An array can outlive its batch. PyTorch ignores the mark for read-only, so everything shared has a type that allows every pattern of bits, and nothing written there changes a flight. The unsafe code is one file, which has the argument. |
| Environments of Gymnasium | The next episode begins in the step after the end, and arrays are copies, unless asked otherwise | Both are what Gymnasium's own do. A learner that keeps two observations in a row would otherwise find them equal. |
| Units and axes | SI; x forward, y left, z up, as in MuJoCo | JSBSim's feet, pounds and z-down axes are converted at the boundary and its property names still answer in its own units. |

Detailed reasoning and alternatives are in each change's `design.md`.

One workspace can hold Termite and gpui-component: `termite-tui` 1.0.0, `gpui` 0.3.0 and `gpui-component` 1.2.0 resolve and compile together, tried on macOS. They need not be, because the desktop app has a workspace of its own.

## Rules that hold everywhere

- Public functions do not panic on user input. Errors name the file, line and element.
- The same model, seed and backend give the same result, whatever the thread count.
- Nothing is dropped silently: an element that is read but not simulated gives a warning, or an error in strict mode.
- Compiled models are immutable and shareable; simulations are independent.
- Stepping allocates no memory. With several threads, each thread allocates a few small pieces once.
- No telemetry. Network ports open only when asked for, and on the local machine unless told otherwise.

## Independence and licences

rustaerial is under the [MIT licence](../LICENSE), as are rustscape and robo-editor.

- **JSBSim is LGPL-2.1.** Its source may be read to learn how something works. It may not be copied, or translated line by line into Rust, because the result would fall under the LGPL. See the steps below. Its aircraft files are not copied here; tests read them from a separate checkout.
- **rustscape is MIT** and belongs to the same owner. Its code may be used directly or copied, with its copyright notice.
- **MuJoCo is Apache-2.0.** Adapting its code is allowed if the notice is kept and the file says so.

### Learning from JSBSim's source

1. Look first in the paper or textbook that the source cites.
2. If that does not settle it, read the source and write down the behaviour in your own words and equations in `docs/notes/`, with the file and commit that you read.
3. Write the Rust code from the note, with our own structure and names, not with the source open beside it.
4. Check it against results from running JSBSim.

## What rustscape offers

[rustscape](https://github.com/vanedaltro/rustscape) was read at commit `4493996b` (29 December 2026). It is not on crates.io yet, so it is used as a git dependency at a fixed commit. Before rustaerial is published on crates.io, the parts it uses must be published too.

| Part of rustscape | Use here | Change |
|---|---|---|
| `rustscape-step`: STEP assemblies, mass from exact surfaces, closed triangles, frames on holes and faces, proposed joints | Directly, as the STEP reader | `add-cad-import` |
| `rustscape-units` | Not used so far. The aerial block needs 29 unit names, which are a short table in `rustaerial-format` | `add-model-format` |
| `xtask`, `rustscape-conformance` | Copied and adapted | `bootstrap-workspace` |
| `rustscape-multibody`: reading STL, mass properties of triangles | Directly, in `rustaerial-cad` only | `add-cad-import` |
| `rustscape-multibody`: joint trees, contact between convex shapes, URDF, mass properties | As a second reference for tests, and for ideas. It builds equations for an implicit solver, which does not suit thousands of fast copies | `add-flight-core`, `add-contact`, `add-model-format` |
| `rustscape-python` | For the layout of the package and wheels | `add-rl-environments` |
| Trim, linearisation and fitting in `rustscape-solve` and `rustscape-analysis` | For ideas | `add-trim-and-linearization` |
| Electrical library | Detailed motor and battery models, later | Backlog |
