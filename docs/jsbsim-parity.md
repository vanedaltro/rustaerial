# JSBSim parity

The features of JSBSim, where each lands here, and what we would do better. The list was taken from JSBSim's source at commit `bc0b8b57` (29 December 2026), because its reference manual still has empty pages, among them the one about configuration files.

No row is done yet. Those of `add-flight-control` work, and [scripts](../conformance/README.md#references-beside-the-cases) compare each component after every step, and aircraft that fly with their own control systems. Of propulsion, brushless motors with fixed propellers work. Those of `add-jsbsim-models` work too, and other scripts compare them: mass, functions, tables, all axes, contact points, external forces, starts and the names of all these values. What is left of them is smooth interpolation, tables from CSV files, and the names that other parts of JSBSim give. [A guide](jsbsim-aircraft.md) shows how to fly such files. The parts of `add-flight-core` work: bodies and joints, three integrators, the standard atmosphere, and repeatable random numbers. So do those of `add-rotor-propulsion`: electric motors, batteries, and propellers with tables, and those of `add-sensors`: accelerometers, gyroscopes, magnetometers and more, with noise, drift, delay, steps and failures. Wind, turbulence, gusts and weather of `add-atmosphere-and-wind` [work](wind.md) and are compared with JSBSim. Of the rest, only the thrust and power of propellers has been compared with JSBSim itself, and a row becomes *done* only when all of it has such a test. [Trims, sweeps and linear models](trim.md) of `add-trim-and-linearization` work, and gliding aircraft and the F450 are compared with JSBSim. Aircraft with fuel engines can only be trimmed for a glide.

## Equations of motion

| JSBSim | Change | Improvement |
|---|---|---|
| Six-degree-of-freedom rigid body, quaternion attitude | `add-flight-core` | Any number of bodies and joints |
| Integrators: Euler, trapezoidal, Adams-Bashforth 2 to 5, Buss 1 and 2, local linearisation, implicit midpoint | `add-flight-core` for semi-implicit Euler, RK4 and implicit; `add-planet-model` for the rest | Runge-Kutta, and error reported against a finer step |
| Rotating Earth, inertial and Earth-fixed frames | `add-planet-model` | Optional, so learning does not pay for it |
| Gravity: standard and WGS84 with J2 | `add-planet-model` | |
| Other planets by `<planet>`; Moon and Mars examples | `add-planet-model` | |
| Gravity-gradient torque | `add-planet-model` | |
| Hold-down | `add-scripts-and-outputs` | |
| Child bodies by `<child>` | `add-aerial-manipulation` | Real joints and separation, with momentum kept |

## Mass

| JSBSim | Change | Improvement |
|---|---|---|
| Empty mass, inertia, centre of gravity, point masses, shaped point masses | `add-jsbsim-models` | Computed from CAD |
| Mass and inertia that follow fuel | `add-engine-library` | |

## Aerodynamics

| JSBSim | Change | Improvement |
|---|---|---|
| Force and moment build-up by axis, in wind, body, axial-normal and stability frames | `add-jsbsim-models` | Any body, not only one |
| Functions: arithmetic, trigonometry, logic, `switch`, `interpolate1d`, random numbers, frame rotations | `add-jsbsim-models` | Compiled instead of walked as a tree; random numbers repeat per environment |
| Tables of 1, 2 and 3 dimensions; internal and shared | `add-jsbsim-models` | CSV files; optional smooth interpolation |
| Template functions, `pre` and `post` functions | `add-jsbsim-models` | |
| Stall hysteresis, angle limits, reference-point shift, ground effect by functions | `add-jsbsim-models` | |
| Not in JSBSim | `add-vtol-aerodynamics` | Wings by strips beyond stall, rotor wash on wings, rotors near ground and in their own wake |

## Propulsion

| JSBSim | Change | Improvement |
|---|---|---|
| Electric engine, brushless motor | `add-rotor-propulsion` | Battery with voltage sag and charge, and a speed controller, both done. Heat is in no change yet |
| Propeller: thrust and power tables, gyroscopic torque | `add-rotor-propulsion` | Tables agree with JSBSim within 2e-10. Reads APC data files. Counts the steps outside of a table. Blade-element model without tables in `add-vtol-aerodynamics` |
| Propeller: variable pitch, constant speed | `add-engine-library` | |
| Propeller: Mach and speed factors, P-factor | In no change yet | |
| Helicopter rotor with collective and cyclic, flapping, inflow lag, ground effect | `add-vtol-aerodynamics` | Blade-element model and vortex ring state |
| Transmission: clutch, brake, free wheel | `add-engine-library` | |
| Piston engine with boost and mixture | `add-engine-library` | |
| Turbine with start, stall, seizure, fire, reverse, afterburner and water injection | `add-engine-library` | |
| Turboprop | `add-engine-library` | |
| Rocket, solid and liquid; nozzle | `add-engine-library` | |
| Direct thruster, thrust vectoring | `add-model-format`, `add-rotor-propulsion` | Any actuator at a site is a thruster. Vectoring by real joints |
| Tanks: priority, standpipe, density, temperature, grain shape, dumping, refuelling, transfer, unusable fuel | `add-engine-library` | |

## Control systems

| JSBSim | Change | Improvement |
|---|---|---|
| `flight_control`, `autopilot`, `system`, channels with their own rate and switch | `add-flight-control` | |
| `summer`, `pure_gain`, `scheduled_gain`, `aerosurface_scale`, `deadband`, `switch`, `kinematic`, `fcs_function`, `distributor` | `add-flight-control` | |
| `lag_filter`, `lead_lag_filter`, `washout_filter`, `second_order_filter`, `integrator`, `pid` | `add-flight-control` | Multirotor mixers and rate controllers as ready parts |
| `actuator` with lag, rate limit, hysteresis, bias, failures; `linear_actuator` | `add-flight-control` | |
| `sensor`, `accelerometer`, `gyro`, `magnetometer` with noise, drift, delay, steps, failures | `add-flight-control`, on top of `add-sensors` | Noise given as in data sheets, bias instability, scale and misalignment, and the same errors for the same seed. Also GPS, barometer, airspeed, optical flow and range finders. The field of the Earth is that of the World Magnetic Model |
| `waypoint_heading`, `waypoint_distance`, `angle` | `add-flight-control` | |

## Ground

| JSBSim | Change | Improvement |
|---|---|---|
| Contact points `BOGEY` and `STRUCTURE`: springs, damping, rebound, friction, cornering | `add-jsbsim-models` | |
| Steering, castering, brakes, retraction | `add-jsbsim-models` | |
| Solid and soft surfaces, bumpiness, ground callback for terrain | `add-contact` | Meshes, height fields, objects that move |

## Air

| JSBSim | Change | Improvement |
|---|---|---|
| Standard atmosphere 1976, with offsets, gradients and humidity | `add-flight-core`, offsets in `add-atmosphere-and-wind` | The standard table is computed, and compared with JSBSim and the printed tables. Rotors and drag areas can follow it. Days that differ from it work, and each copy can have its own |
| MSIS and Mars atmospheres | `add-planet-model` | |
| Steady wind, 1-cosine gust, turbulence (standard, Culp, Milspec, Tustin), downburst | `add-atmosphere-and-wind` | Wind that varies over the vehicle and in space; wind from a file. All work and are compared with JSBSim, except downbursts, which have no effect in JSBSim 1.3.3. [The strength](notes/jsbsim-air.md#turbulence) of roll differs near the ground. Also von Kármán turbulence, and turbulence for what hovers |

## Other forces

| JSBSim | Change | Improvement |
|---|---|---|
| `external_reactions`: forces and moments in body, local or wind frame | `add-jsbsim-models` | |
| Gas cells and ballonets: hydrogen, helium, air | `add-lighter-than-air` | |

## Running and analysing

| JSBSim | Change | Improvement |
|---|---|---|
| Property tree, set from anywhere | `add-jsbsim-models` | Typed, with units, and resolved once so that access costs nothing |
| Initial conditions, including version 2 files | `add-jsbsim-models` | |
| Trim: longitudinal, full, ground, pull-up, turn, custom; simplex trim | `add-trim-and-linearization` | Says what prevents a trim; any number can be given or found, such as the tilt with the least power; finds transition corridors; an autopilot can stay on. All modes work, and [the note](notes/jsbsim-trim.md) has what JSBSim's own trim leaves beside ours |
| Linearisation to state space | `add-trim-and-linearization` | Exports to NumPy and MATLAB; the modes with their damping; models over steps with all that filters remember; an estimate of the error |
| Scripts with events, conditions, ramps, steps, notifications | `add-scripts-and-outputs` | |
| Output: CSV, tabular, terminal, socket, FlightGear | `add-scripts-and-outputs` | Parquet; no cost when off |
| Input: TCP commands, UDP values | `add-scripts-and-outputs` | Local unless told otherwise |
| Command line: all options, `--catalog`, real time, suspend | `add-command-line`, `add-scripts-and-outputs` | Terminal app and MCP |
| C++, Python, MATLAB, Julia, Unreal | Rust and Python; a C interface is in the backlog | Batches |
| Aeromatic, which drafts an aircraft from basic data | `add-vtol-aerodynamics` | Drafts from the CAD shape |
| Reset and repeatable random seeds | `add-flight-core` | For each copy; the same numbers for any number of threads |

## What neither JSBSim nor MuJoCo offers in one place

1. Aerodynamic tables, rotor models and contact on the same articulated vehicle.
2. Thousands of such vehicles in parallel, on the CPU first and the GPU later.
3. Transitions between hover and forward flight as a tested case.
4. One file that MuJoCo opens too.
5. CAD to a flying model in a few minutes.
6. An interface for assistants with the same operations as the apps.
