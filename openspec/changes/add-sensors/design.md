# Design

## Context

JSBSim has inertial and magnetic sensors with simple noise. MuJoCo has many sensors and leaves noise to the user. Autopilots under test need barometer, GPS and magnetometer as well.

## Goals / Non-Goals

**Goals:**

- Noise given in the units of data sheets.
- Repeatable errors for each copy.

**Non-Goals:**

- Camera images, which `add-viewer` provides; realistic pictures.

## Decisions

- **Every sensor is a true value followed by the same chain of errors:** scale and misalignment, bias, noise, drift, range, steps, delay. One implementation serves all.
- **Noise density and bias instability are inputs,** converted to the sampling rate. A plain standard deviation is accepted too. The density is the coefficient *N* of IEEE Std 952. That of a data sheet is √2 times as large, because it counts only positive frequencies, and `part` converts it.
- **The errors act after the step has succeeded,** on true values from its start, which is when MuJoCo measures. So a reading without delay is one step old, and a step that fails changes no sensor.
- **`noise` of MuJoCo stays without effect,** as in MuJoCo 4.2.0, which only stores it. `cutoff`, `interval`, `delay`, `nsample` and `interp` have the same meaning as there, which stored results of MuJoCo verify. MuJoCo adds up its clock, and the rounding can make it measure one step late: with 2 ms and a period of 10 ms that begins after 2.03 s. We count steps, so ours stays on time. The steps from one measurement to the next are a fraction of whole numbers, such as 4/3 for 150 Hz at 5 ms, so nothing is rounded in 32 bit either.
- **The bias instability is a sum of four Gauss-Markov processes.** Its Allan deviation is within 6 % of the stated flat part from 3 s to 600 s. One process alone would be flat nowhere.
- **Failures belong to a copy:** stuck, silent, or with a larger bias. They change between any two steps.
- **MuJoCo sensors keep their order in the output,** and an aerial element adds errors to a sensor by name.
- **Range finders use the collision shapes,** so there is one description of the world.
- **What a sensor means is that of MuJoCo where it has one,** also where that is a convention: a range finder shows -1 without a hit, and the direction between two shapes turns round when they overlap. Only the torque on the world differs, where MuJoCo adds torques about different points.
- **A load cell leaves out what acts on the body from outside:** contacts, applied forces, propellers and drag areas. MuJoCo knows only the first two. Actuators at sites and the simple fluid models count as in MuJoCo, that is, they are not taken off.
- **A `Place` has latitude, longitude, altitude, the compass direction of the world's x axis, and a year with a fraction.** It is one optional part of the options, in `rustaerial-model`, and gives the position on WGS 84. The world itself stays flat. `add-planet-model` can add its own fields there, and sensors keep asking the place.
- **The magnetic field comes from the World Magnetic Model 2025** if the place has a year, and from the constant of the options, as in MuJoCo, if not. The whole sum is computed once, with its gradient, when a simulation starts. That is exact to about 1 nT within 10 km. A year outside 2025 to 2030 is refused, because the coefficients do not hold there.
- **Pressure and the field of the Earth come from a stage in `rustaerial-flight`,** because the dynamics know neither air nor planet. `ForceStage::measure` lets every stage answer for a sensor.
- **A force stage says by its kind whether it counts as load from outside.** Therefore drag areas moved from `Air` to `Aerodynamics`.

## Risks / Trade-offs

- [The coefficients of the magnetic field end in 2030] → a new file of the same form replaces them, and a test compares the years.
- [Sensors see only collision shapes, and meshes only as their convex hull] → documented; a file can add shapes that nothing touches.
- [Delays need a history for each copy] → a ring of fixed length, sized from the model.
