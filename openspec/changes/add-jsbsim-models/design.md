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

### Foundation

These were made while implementing task 1.1 and the reader.

- **The document keeps the file as it is.** `fdm_config` stays the root. A file that a section names is attached to that section as its block, so every message has the place in the real file. A missing file of a simulated part is an error, and a warning for the others. A file that several parts name, such as two engines of one kind, is read and kept once.
- **What is not simulated is a warning that names the change that brings it.** `flight_control`, `autopilot`, `system`: `add-flight-control`; `propulsion`: `add-engine-library`; `buoyant_forces`: `add-lighter-than-air`; `input` and `output`: `add-scripts-and-outputs`; `planet`: `add-planet-model`; `child`: `add-aerial-manipulation`. Mistakes inside them are warnings too. Two files in JSBSim's `systems` folder have XML entities, which our reader refuses, and `add-flight-control` has to decide about these.
- **An aircraft is a list entry of the model, on any body.** The model knows nothing of formats. `AircraftSpec` has properties, registers, tables, and one program of flat instructions for each part. A program writes only to registers, so a graphics card can run it later. The scene has only a sketch.
- **Each copy keeps a few numbers in its state** (`State::properties`): own properties and control positions that something uses, and results of the step before that a program needs. So a saved state continues exactly, and models without aircraft keep nothing. In the first step nothing is remembered yet, so its forces are computed twice.
- **The origin of the body is the centre of mass at the start.** The axes are x forward, y left, z up. Places in the drawing are turned while loading. `Geometry` has both.
- **JSBSim's names are a table of our own**: name, unit, sign and the value behind it. A name that another change brings is 0 with one warning, unless the file sets it. A name that nothing knows is an error with the function, the line and a suggestion.
- **In a session**, `aircraft/<name>/...` has SI units. JSBSim's names stand alone if there is one aircraft, and are below `aircraft/<name>/jsbsim/` if there are more. Both can be changed where JSBSim allows it.
- **Without initial conditions** an aircraft is on the equator at sea level with its nose to the north, with the gravity of WGS 84 there and steps of 1/120 s.
- **Impossible moments of inertia are allowed for aircraft only**, because ten published files have them. `MassProperties::check_estimate` lets them pass; every other body keeps the full check.
- **Units are exact, although JSBSim's are rounded.** Comparisons allow 2e-5 relative for that; the notes give the measured differences.
- **Comparisons are made on a ball that stands still,** which `with_jsbsim.py` gives to JSBSim as its planet. Our world is flat until `add-planet-model`, so a turning Earth would hide real mistakes.
- **Published aircraft are fetched by the script** at the commit of the tag v1.3.3, with a checksum over all files, and never stored here.

### Mass, ground and starts

These were made while implementing tasks 2.1, 2.2 and 2.4.

- **Tanks are masses that do not change.** They count with their contents at the start. Engines, and with them the use of fuel, come with `add-engine-library`. The weight of gas is missing until `add-lighter-than-air`, so the centre of mass of the three published airships and balloons differs.
- **JSBSim's own balance of springs and friction is kept,** apart from general contact. Friction is found with up to 50 rounds over all points, and begins with the forces of the step before, which each copy keeps. So are the angle of a castered wheel, its slip angle and its speed.
- **Friction sees the forces of gravity, the air and external reactions,** but not those that other stages add later in the step, such as rotors on the same body. `add-engine-library` has to add thrust before it.
- **A contact without `spring_coeff` has no spring,** with a warning. JSBSim 1.3.3 has no spring there either, as experiments show.
- **Values of a contact can be read, and `fcs/steer-pos-deg` too.** Changes go through the commands, as the next step would overwrite them.
- **Initial conditions take the place of a keyframe,** so every program that can start from a keyframe has them without an argument of its own. The place, wind and gravity are those of the world, and the rest is the keyframe.
- **Places are geodetic and the world is flat.** `h-sl` is the height above the ellipsoid. JSBSim's own counts from the centre of the Earth and differs by up to 6e-6.
- **A start uses the air of JSBSim, and the flight ours.** JSBSim's molecular weight of air differs in the sixth digit, and a start with `vc` or `mach` in our own air would differ by 2e-6. With its number, which [the note](../../../docs/notes/jsbsim-start.md) gives, every start agrees within 1e-6.
- **One mistake of JSBSim is not repeated:** with `planet_position_angle` other than zero, it does not turn a velocity in the axes `ECI` into those of the Earth. Ours does.
- **A `radius` in a start is taken as JSBSim takes it,** as a height above sea level at the equator, although the file says something else. At 47 degrees the literal meaning would be 37,600 ft higher. The specification asks for JSBSim's start, and someone who wrote such a file chose the number by what JSBSim did with it. [The note](../../../docs/notes/jsbsim-start.md) explains it.
- **Not yet simulated, with a warning that says so:** running engines and trim in a start, the turning of the Earth, and external forces in axes `INERTIAL`.

Measured by `ground_with_jsbsim.py` for our two aircraft and all published ones that JSBSim can run:

| Value | Largest difference | Allowed |
|---|---|---|
| Mass | 1.4e-8 | 1e-7 |
| Centre of mass | 5.5e-7 in | 1e-5 in |
| Inertia | 1.4e-8, and 9e-5 in kg m2, which JSBSim rounds | 1e-7 and 1e-4 |
| Start | 6e-7 | 1e-6 |
| `c172x` after standing 60 s, height and pitch | 1.3e-7 and 6e-6 | 1e-4 |

### Functions, tables and aerodynamics

- **Every value has a register, and a program is a list of `(operation, three registers, result)`.** What depends only on fixed numbers is computed while loading, and the same operation on the same registers once. Operations with more inputs read registers that follow one another. Nothing in the step is a tree, a pointer or an allocation.
- **All inputs are computed, also those that a condition does not choose.** A graphics card does the same.
- **A name is found in the order of JSBSim.** An operation with a name is computed for who reads it. A function that is read before its turn gives the step before, and in the first step that is found by computing all until nothing changes, 16 times at most.
- **Templates are expanded for each input,** up to 100,000 operations and inputs together, where long texts count more. So a small file cannot ask for endless memory. All uses share one copy of each table. Everything that is compiled asks the loader for its memory first, 200 bytes for each part, which is also where a program with a time limit can stop it.
- **A property name can have any length.** A name below one of a control system is found by hashes that each go on from the folder before, so the time does not grow with the square of the length.
- **Tables are flat numbers.** A fourth input and more become several tables and one interpolation between them, up to 8 inputs.
- **Axes that do not fit together are an error,** although JSBSim only warns. So is an unknown operation, which JSBSim leaves out.
- **The result of a step that has no value, such as a wrong `switch`, is not a number.** JSBSim ends its program. What is remembered for the next step is limited to 1e38, because functions can be infinite where nothing uses them.
- **Random numbers belong to the seed, the copy and the step,** in a stream of their own (253), so runs repeat.
- **An aircraft can be any body.** Without a free joint, its acceleration is added up over the joints between it and the world. This is only done for such bodies.
- **`aerodynamics` in the aerial block** has the same reader. Its units are SI, and sizes must name theirs, so that no number is silently in feet. `units="jsbsim"` takes a part of a JSBSim file as it is.
- **The comparison gives JSBSim our air.** Its rounded constants make its speed of sound 1.7e-6 larger, and steep tables over the Mach number make up to 6e-5 of that in a torque. With the same air, the forces and torques of five published aircraft and of our own in five systems of axes agree within 4e-8 in 1,000 states each.
- Smooth interpolation and tables from files of numbers are in `docs/jsbsim-parity.md` as improvements. The specification does not ask for them, and they are not done here.

### Glides, conversion and speed

These were made while implementing task group 3.

- **Aircraft of JSBSim begin with Runge-Kutta 4.** With Euler the `c172x` misses the limits of the specification: 1.73 ft and 0.295 degrees after 60 s. JSBSim has an explicit Euler for rotation, and ours is semi-implicit, so the same step does not give the same flight. `simulation/integrator` still changes it.
- **The glides are compared with both programs as they are,** near the equator. Further north the turning Earth alone makes more than 0.1 degrees in a minute: 0.163 at 47 degrees. This is not simulated until `add-planet-model`.
- **The tolerances that the script holds** are those of the specification, 1 ft and 0.1 degrees, and a tenth of them without the Earth and with small steps. The second pair shows that no other difference hides behind the first.
- **A converted aircraft is a MuJoCo model with the element `aircraft`** in its aerial block. That holds the sections of JSBSim as they are, with their comments, and the mass is that of the body. The alternative was to translate every function into SI units, which would change the last digits and lose the words of the author.
- **The converted model must be equal to the original,** not only similar. The session compares the two before it writes the file, so the flight is the same to the last bit. This holds for all 59 published aircraft.
- **What is not simulated is left out,** with a warning. Names that it would give become properties that start with zero.
- **A conversion needs the start,** because the place, gravity and wind belong to the world. `--keyframe` names it, as for a run.
- **Never in place:** JSBSim could not read its file any more.
- **The scene has a sketch** of wing, tail and contacts, so that the programs that draw show something. Nothing collides with it.

Glides of 60 s from 10,000 ft (the sailplane: 1,640 ft), measured by `glide_with_jsbsim.py`:

| Aircraft | Both as usual | Without the Earth, steps of 1/960 s |
|---|---|---|
| sailplane, ours | 0.11 ft, 0.027 degrees | 0.008 ft, 0.0031 degrees |
| `c172x` | 0.39 ft, 0.059 degrees | 0.025 ft, 0.0071 degrees |
| `c310` | 0.31 ft, 0.025 degrees | 0.032 ft, 0.0015 degrees |
| `sgs126` | 0.49 ft, 0.048 degrees | 0.060 ft, 0.0059 degrees |
| Allowed | 1 ft, 0.1 degrees | 0.1 ft, 0.01 degrees |

Speed, as measured for [the benchmarks](../../../docs/benchmarks.md#aircraft-beside-jsbsim):

- **The goal to be faster than JSBSim on the same model is met with Euler and missed with Runge-Kutta 4.** With only the parts that both have, Euler is 2.6 to 3.0 times as fast, and Runge-Kutta 4 is 0.8 to 0.9 times as fast. It computes all forces four times in a step. The exact flight is the default, because someone who opens a file of JSBSim expects its flight.
- **Numbers that come from the state are copied in a loop of their own.** They are most of the registers, such as 32 for the contacts of a small aircraft. This made a step 3 to 5 % shorter.
- What is left is spread over the functions, the conversion of the motion into named values, and the contacts, so no single part would close the gap.

Notes: [`jsbsim-step.md`](../../../docs/notes/jsbsim-step.md), [`jsbsim-functions.md`](../../../docs/notes/jsbsim-functions.md), [`jsbsim-mass.md`](../../../docs/notes/jsbsim-mass.md), [`jsbsim-ground.md`](../../../docs/notes/jsbsim-ground.md), [`jsbsim-start.md`](../../../docs/notes/jsbsim-start.md), [`jsbsim-files.md`](../../../docs/notes/jsbsim-files.md) and [`jsbsim-properties.md`](../../../docs/notes/jsbsim-properties.md).

## Risks / Trade-offs

- [Undocumented behaviour] → found by experiments with small files or by reading the source, and written down with the test.
- [Accidental copying] → the steps in `docs/architecture.md` apply: read, write a note, then implement from the note.
