# Conformance

Each case compares a result of ours with files that JSBSim, MuJoCo or an exact solution made. The comparison itself needs no Python:

```sh
cargo run -p rustaerial-conformance
```

It prints every result, writes `report.md` and `report.json` to `target/conformance/`, and exits with an error if a case fails, cannot be read, or if there are no cases. To use other folders, name the suite and then the report folder: `cargo run -p rustaerial-conformance -- <suite> <report>`.

## What is here

| Path | Content |
|---|---|
| `features.toml` | The features whose status is reported |
| `cases/<case>/case.toml` | What is tested, against what, and how exactly |
| `cases/<case>/<program>.xml` | Model for the reference program, written by us |
| `cases/<case>/<program>.toml` | How to run it: duration, sample interval, start values, constant loads |
| `cases/<case>/model.json` | For our engine: MuJoCo's compiled model with the start and loads, written by the script |
| `cases/<case>/propeller.toml` | A propeller and the conditions to compare it at, for our engine and the script |
| `cases/<case>/rotors.toml` | Rotors and batteries of an engine case, which MuJoCo does not have, for our engine and the script |
| `cases/<case>/reference-<program>.csv` | Its results |
| `cases/<case>/reference-<program>.toml` | Where they come from: program, version, script, input files, integrator, step, number of samples |
| `references/` | The script `generate.py` that makes the results, its parts, and the pinned versions |

## Adding a case

1. Create a folder in `cases/`. Write the model and the run settings for each reference program yourself; `falling-body` is an example. Never add JSBSim's own aircraft, engine or script files: they are under the LGPL.
2. Write `case.toml`:

   ```toml
   description = "A body falls without air"
   features = ["free-fall"]            # ids from features.toml

   [subject]
   kind = "closed-form"                # or "engine", see below
   parameters = { g = 9.81, h = 100.0 }
   signals = { "body.z" = "h - g*t^2/2", "body.vz" = "-g*t" }

   [[reference]]                       # one for each program
   program = "mujoco"
   file = "reference-mujoco.csv"

   [reference.tolerance."body.z"]      # one for each signal
   absolute = 1e-9                     # in the unit of the signal
   relative = 0.0                      # share of the reference value
   reason = "why this size"

   [reference.tolerance."body.vz"]
   absolute = 1e-9
   relative = 0.0
   reason = "why this size"
   ```

3. Make the reference files. This needs Python 3.12 or newer. Install the pinned programs in a virtual environment, then name the case:

   ```sh
   python -m pip install -r conformance/references/requirements.txt
   python conformance/references/generate.py --write <case>
   python conformance/references/generate.py --check <case>
   ```

4. Run the comparison. Then change a formula, or a number in `model.json`, slightly and see the case fail, so that you know the tolerance is not too wide.

## Testing our engine

An engine case has this subject:

```toml
[subject]
kind = "engine"
signals = ["drone.z", "drone.attitude", "energy"]
```

Nobody types the model twice. You write `mujoco.xml`; `generate.py --write` compiles it with MuJoCo and exports the result to `model.json`, which our engine reads. The step and the integrator are part of it. What the export does not cover, such as joint limits or tendons, is an error, and so is a contact during the run: [the tests of the file format](#references-beside-the-cases) compare these. The start is the first keyframe of the XML, or the described pose at rest.

| Signal | Meaning |
|---|---|
| `<body>.x`, `.y`, `.z` | Position of the body's origin in the world |
| `<body>.vx`, `.vy`, `.vz` | Its velocity, in world axes |
| `<body>.attitude` | Attitude in the world. The CSV file has four columns, `<body>.attitude.w` to `.z` |
| `<body>.wx`, `.wy`, `.wz` | Angular velocity in body axes |
| `<joint>.position`, `.velocity` | Of a hinge or slide joint |
| `<actuator>.force` | Force of an actuator, before its gear |
| `<actuator>.activation` | Its activation, if it has one |
| `<rotor>.speed` | How fast a rotor turns, in rad/s |
| `<battery>.charge` | The charge that was taken from a battery, in coulomb |
| `energy` | Kinetic and potential energy, with springs, as MuJoCo defines it |

An attitude is compared as the angle between ours and the reference, in rad. The sign of the quaternion does not matter. In the report, our value is that angle and the reference is 0.

`mujoco.toml` can also hold:

```toml
model = "../tree-euler/mujoco.xml"    # the model of another case
integrator = "RK4"                    # instead of the one in the model: Euler, RK4 or implicitfast
timestep = 0.004                      # instead of the one in the model

[body_forces.drone]                   # constant, at the centre of mass, in world axes
force = [1.0, 0.0, 0.0]
torque = [0.0, 0.0, 0.1]

[controls]                            # constant, instead of those in the keyframe
m1 = 2.9

[joint_forces]                        # constant, one number for each velocity
hinge = [0.4]
```

The program `exact` is the exact solution of a free body that tumbles, in `references/exact.py`. It reads `model.json` as well.

### Rotors

`rotors = "rotors.toml"` in the subject adds rotors and batteries to `model.json`. Each rotor replaces an actuator, and turns steadily with `control_before` until the start. `motor-step` is an example. Its reference, the program `motor`, is `references/motor.py`: the equations of motor, propeller and battery in Runge-Kutta steps of 0.01 ms. `motor.toml` holds the duration and sample interval.

### Propellers

```toml
[subject]
kind = "propeller"
signals = ["thrust", "power"]         # and "efficiency"
```

This compares single conditions and no motion. `propeller.toml` has the diameter, the table of coefficients, and for each condition the turns per minute, the advance ratio and the density of the air. The column `time` of the CSV file is the number of the condition, from 1.

- **`jsbsim`** gets a propeller with the same table on a test stand that `references/propeller.py` makes. JSBSim lets nobody set the speed of a propeller, so the script moves the throttle until the speed is right.
- **`uiuc`** are measurements from the [UIUC Propeller Database](https://m-selig.ae.illinois.edu/props/propDB.html). It names no licence, so do not add its files: a case may cite the few values that it needs, with their source.

### Tolerances of engine cases

This is for motions compared with MuJoCo. With the same integrator and step as MuJoCo, only rounding differs. How much that matters depends on how fast small errors grow, which this command measures:

```sh
python conformance/references/generate.py --growth <case>
```

It moves each position, velocity and activation of the start by 1e-7 and prints how many times larger the change of each signal gets. If the growth explodes during the run, the motion is chaotic: choose another start. The last column is the tolerance to use. It assumes that each step rounds by at most 4 units in the last place (8.9e-16) of the largest number, that all these errors add up, and that both programs make them: 2 * steps * 8.9e-16 * largest number * growth. That is a cautious estimate, not a proof.

## References beside the cases

Some tests need many small examples instead of a motion. Their data and the script that makes it are with the tests:

| Script | Content |
|---|---|
| `crates/rustaerial-dynamics/tests/data/pairs.py` | Whether and where 10,440 pairs of shapes touch, from MuJoCo |
| `crates/rustaerial-dynamics/tests/data/sensors.py` | Readings of accelerometers and gyroscopes with every integrator, and when readings with rates and delays arrive, from MuJoCo |
| `crates/rustaerial-dynamics/tests/data/trees.py` | Accelerations and steps of 60 random joint trees, from MuJoCo |
| `crates/rustaerial-dynamics/tests/data/truth.py` | What all sensors show that MuJoCo has: on two vehicles with contacts, limits and actuators, 149 rays at all shapes, and 30 pairs of shapes at three distances |
| `crates/rustaerial-flight/tests/data/fluid.py` | Fluid forces on 160 random bodies, from MuJoCo |
| `crates/rustaerial-flight/tests/data/atmosphere.py` | The standard atmosphere, from JSBSim |
| `crates/rustaerial-flight/tests/data/turbulence.py` | The strength of turbulence by height, and its spectra, from the formulas of the specification |
| `crates/rustaerial-format/tests/data/schema.py` | The elements and attributes that MuJoCo knows |
| `crates/rustaerial-format/tests/data/saved.py` | Our portable files after MuJoCo loaded and saved them, to see that the aerial block survives. It also lets MuJoCo fly `examples/quadrotor.xml` |
| `crates/rustaerial-format/tests/data/compile.py` | What MuJoCo compiles from our test models, and how it refuses wrong files |
| `crates/rustaerial-format/tests/data/contact.py` | Which shapes can touch and with which values, the forces of contacts, joint limits and friction loss, where joints come to rest, and how bodies slide, roll, land and lie on each other, from MuJoCo |
| `crates/rustaerial-format/tests/data/flight.py` | What 47 sensors show during a flight of a quadcopter with a gimbal, a load and a gripper, from take-off to landing, from MuJoCo. Plain motors take the place of rotors there |
| `crates/rustaerial-format/tests/data/meshes.py` | The mesh files of our test models that are not text |

Each takes `--write` or `--check`, and CI checks them all.

`crates/rustaerial-format/tests/data/public.py` compares public models, whose files are not stored here. It fetches them at fixed commits into a folder outside of this repository. CI does this too:

```sh
python crates/rustaerial-format/tests/data/public.py --fetch ../public-models
python crates/rustaerial-format/tests/data/public.py ../public-models
```

`conformance/references/with_jsbsim.py` compares every named value of an aircraft with JSBSim. Without a folder it uses our own aircraft in `conformance/jsbsim`. The aircraft that JSBSim publishes are not stored here, because of their licence. The script fetches them at a fixed commit and checks their checksum. A test that loads them all finds them by `RUSTAERIAL_JSBSIM`, and tests nothing without it:

```sh
python conformance/references/with_jsbsim.py --fetch ../jsbsim-aircraft
python conformance/references/with_jsbsim.py ../jsbsim-aircraft
RUSTAERIAL_JSBSIM=$PWD/../jsbsim-aircraft cargo test -p rustaerial-format --test format jsbsim
```

`conformance/references/aerodynamics_with_jsbsim.py` does the same for every operation of functions, tables, and the forces of the air: our own aircraft in every system of axes, and with the folder five published ones, each in 1,000 random flight states.

`conformance/references/ground_with_jsbsim.py` takes the same folder. It compares mass, centre of mass and inertia, where every file with initial conditions begins, and aircraft that stand, roll, brake, slide and are pulled. Both programs go through a step in a different way, so each motion is computed with steps of 1/120 and 1/960 s, and the difference has to shrink with the step.

`conformance/references/glide_with_jsbsim.py` also takes it. It compares glides of 60 s: our sailplane, and with the folder three published aircraft. They have to stay within 1 ft and 0.1 degrees with the usual settings of both programs, and within a tenth of that on a large planet that stands still, with small steps. `--write` makes the flight that `crates/rustaerial-session/tests/jsbsim.rs` compares without Python.

`conformance/references/controls_with_jsbsim.py` needs no folder. It compares control systems after each step, for steps, ramps and random signals. Each file in `conformance/jsbsim/controls` is one `flight_control` section, and the script finds new ones by itself. It also follows the stick of our aircraft `mule` to its elevator, and finds out how many steps late a control system sees each value. Files with a delay in seconds also run with 50 and 1,000 steps a second.

`conformance/references/power_with_jsbsim.py` takes the folder again. It compares the electric engine alone, with its propeller changed in several ways, and then flights with control systems and commands that change: our aircraft `courier`, and with the folder the F450 under power and the c172x and f16 in a glide. The limits are 1 ft and 0.2 degrees on a flat Earth, and a tenth of that with steps of 1/960 s, because what is left has to come from the steps. With the round Earth of JSBSim it only prints the differences. `--write` makes the flight of the courier for `crates/rustaerial-session/tests/jsbsim.rs`.

`conformance/references/air_with_jsbsim.py` compares wind and air by their names in JSBSim, at one moment or along a flight. Its cases are in `conformance/references/air_cases`, one file for each topic. These are steady wind, the standard atmosphere, days that differ from it, and gusts. Turbulence has other random numbers than JSBSim, so its strength and spectrum are compared, in records of 1,000 s.

`conformance/references/trim_with_jsbsim.py` compares steady flights. It solves each case for the accelerations that JSBSim computes, and compares the angles and controls with those of our trim. It also gives our state to JSBSim, where no acceleration may be left. Its cases are in `conformance/references/trim_cases`, one file for each topic, and with the folder those with published aircraft run too: glides of the c172x and the sgs126, and the F450 in the air and on the ground. Last, JSBSim's own trim runs in each of its modes beside ours, and the script prints what each leaves. [This note](../docs/notes/jsbsim-trim.md) says why that trim is no exact reference.

`conformance/references/linear_with_jsbsim.py` compares linear models around steady glides. It makes one of the accelerations that JSBSim computes, and compares the eigenvalues, and what the controls do to speed and attitude. With the folder it also compares the c172x with JSBSim's own linearisation. [This note](../docs/notes/jsbsim-linearization.md) has the causes of the differences. Its cases are in `conformance/references/linear_cases`.

`conformance/references/speed_with_jsbsim.py` is no test. It measures the steps of both programs for [the benchmarks](../docs/benchmarks.md#aircraft-beside-jsbsim).

## Rules

- A value passes when `|ours - reference| <= absolute + relative * |reference|`. Give the reason for the size, such as the error of the integrator at that step. "It passes" is not a reason.
- The CSV header is `time,<signal>,...`. Values are in SI units, with x forward, y left and z up. Times increase from row to row, and the number of rows must match `samples` in the origin file.
- The subject, the CSV file and the tolerances must name the same signals. Anything missing is an error, so that nothing is skipped unseen.
- Formulas may use `t`, `pi`, the parameters, `+ - * / ^`, brackets, and `sin`, `cos`, `tan`, `sinh`, `cosh`, `tanh`, `atan`, `exp`, `ln`, `sqrt` and `abs`.

## Reading the report

For each reference, the report gives the largest error and the value that comes closest to its own limit, with their time and share of the tolerance.

| Status of a feature | Meaning |
|---|---|
| unverified | No case covers it, or a case that does is not passing |
| harness only | Its cases pass, but their subject is a closed form |
| verified | Its cases pass, and at least one of them runs our engine or its propellers |

A closed form shows that the references and this harness are right. It runs none of our simulation code, so it proves nothing about the engine.
