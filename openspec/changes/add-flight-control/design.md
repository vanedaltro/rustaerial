# Design

## Context

JSBSim has about 25 components in `flight_control`, `autopilot` and `system`. They run in the order of the file, and each writes a property.

## Goals / Non-Goals

**Goals:**

- Published control systems work unchanged.
- The controllers of the learning environments use the same parts.

**Non-Goals:**

- Replacing PX4 or ArduPilot; a graphical editor for control systems.

## Decisions

- **Components join the same compiled list as functions,** with their memory as part of the saved state.
- **JSBSim's order and numerical methods are kept,** since results depend on both.
- **Failures are inputs of the actuators and sensors,** so learning can vary them.
- **Multirotor parts are new elements** under the aerial block and are marked as extensions. They are not written to JSBSim files.
- **A policy can replace any channel.** Its output is written to the property that the channel would have set.

### How a control system runs

- **One program for the whole control system.** All components of all channels become flat operations on the registers of the aircraft, like functions. What adds, limits or chooses uses the operations of functions. `Logic` has the operations that only depend on their inputs, and `Timed` those with a memory in a row of registers. A channel is a range of this list, with a rate and a switch. There are no trees and no boxed functions, so a GPU can take it.
- **Memory is in slots.** A slot is a register that gets its number from the state of the copy before a run and gives it back afterwards: a named number, or a hidden one at the end of `State::properties`. So reset, batches, saving and restoring need nothing new, and nothing is allocated. Registers that are no slots last only for one run, because copies share them.
- **It runs once, at the end of a step,** on the motion just reached. Its outputs then hold for all parts of the next step, also in Runge-Kutta 4. The state between two steps has what JSBSim shows after `run()`. The other choice, at the beginning of a step, would have made `forward` change the state.
- **The first step begins with two runs,** as JSBSim does, with the forces in between. `start_control_systems` does that alone, to look at a copy before its first step.
- **Values are as old as in JSBSim.** `Age` says by the name how late a control system sees a value. The state keeps the late ones.
- **The timestep is resolved when the model is built,** so a model can get another one. A delay in seconds is a number of slots, which depends on the timestep. So `AircraftSpec::fitting` counts the delays again when a simulation begins or is reset with another one. All results are those of JSBSim when it loads the file at that timestep. At most a million numbers are remembered for all delays of an aircraft, and more is an error before any memory is taken, both while a file is loaded and when they are counted again.
- **Names.** All components declare their names before anything is read, so the aerodynamics can use them. They are stored numbers, and everybody can write them. That is also how a policy replaces a channel: it switches the channel off with its `execute` property, and writes the output. Without the switch, what it writes lasts until the channel runs again at the end of the step. A channel without `execute` gets a switch of ours, `channel/<name>/execute`. JSBSim has none there, but otherwise only some channels could be replaced.
- **A name that nothing defines is zero, with a warning,** if a control system reads it. Six of the 59 published aircraft have such names, because FlightGear sets them. JSBSim loads these files and ends at the first step. We let them fly, since a program around us can set the names too. In functions of other parts it stays an error, because there it is a slip of the pen.
- **Kinds of components are in lists, one for each file,** with their name, the numbers below it, and a function that adds the operations. A component without an entry stays a warning.

### Numbers that differ from JSBSim on purpose

- **The component `angle` uses an arc tangent,** and JSBSim an arc cosine. That one loses half of its digits near zero: below about 1e-3 rad it is up to 1.5e-8 rad wrong.
- **Waypoints are computed in 64 bit,** also in models with 32 bit, where a place on the Earth is only known to about half a metre.
- **The magnetic field is the World Magnetic Model of 2025,** which the sensors here have already, and the year is the value `earth/year`. JSBSim has a model of 2005 and the date of the computer. The components differ by about 1 %, so `magnetometer` is compared with our own field, and its errors with JSBSim.
- **Random numbers are our own,** so noise is compared by its distribution.
- **States have only finite numbers.** What would be infinite is kept as 1e38.

### Electric engines

The F450 has four `brushless_dc_motor`, each with a propeller at a place and with an orientation, and two turn the other way. Fuel engines stay with `add-engine-library`.

- **Engines are a part of their own before the aerodynamics,** as in JSBSim. The speed of the propeller is a number of the state, and its acceleration from the start of a step holds for the whole step, as JSBSim does it. So small steps give the same flight.
- **They are not the rotors of `add-rotor-propulsion`.** Those solve the speed by backward Euler with a battery, and would give other flights than JSBSim.
- `fcs/throttle-pos-norm[i]` takes the command before the channels run, and a channel can write over it. [The note](../../../docs/notes/jsbsim-electric.md) has the formulas in our words.

### Controllers for vehicles with rotors

- **One code.** The mixer and the loops were moved from `rustaerial-env` to `rustaerial_sim::multirotor`. The action levels of learning and the new element both use them. Results of the environments are the same to the last bit.
- **The element `controller` is a stage of the simulation** that gives control values at the start of a step, by `ForceStage::steer`. It is not built from components of JSBSim, because its gains follow from the mass, the inertia, the rotors and their measured delay, which a file of components could not know.
- **Its commands and its switch are numbers of the state,** so the command line, the apps, the server and Python set them without anything new. Whoever flies by hand switches it off.
- **The delay of the rotors is measured for all vehicles at the same time.** One after the other, 100 drones with a timestep of 0.01 ms took minutes. Together they take as many steps as one. There are at most 200,000 steps, and all together move at most four million bodies, which takes about five seconds. With a timestep of 1e-300 s it would never end, which the fuzzer found. The loader asks `Files::reserve` for zero bytes before each step, so whoever loads can end it. A simulation that begins measures once more, because its model can be another one.
- **Rotors that are tilted against the torque of the air get another loop about z.** If their thrust turns the vehicle more than the air does, the other way, the reaction of a rotor that gains speed works against the turn at first. In control theory that is a zero in the right half plane at 1/*t*, where *t* is `-yaw_lead`, and no loop can be faster than that. So the gain is at most 0.3/*t*, nothing is told to the rotors in advance, and the observer uses what the rotors do, not what they were told. Measured with rings of 4, 6 and 8 rotors from -0.3 to 0.7 rad, all levels settle. Above 3 s for *t* the vehicle is refused. All others fly as before, to the last bit.
- **The action `properties`** writes any number of an aircraft, and sets switches in `off` to zero. That is how a policy replaces a channel. `start_speed` lets an aircraft with wings begin in flight.

### Flights beside JSBSim

Largest differences in height and attitude, with commands that change:

| Aircraft | Usual settings | Flat Earth | The same with 960 steps a second | With 1,920 |
|---|---|---|---|---|
| Courier, 60 s under power | 0.017 ft, 0.133° | 0.010 ft, 0.133° | 0.003 ft, 0.016° | 0.012 ft, 0.008° |
| F450, 20 s under power | 0.599 ft, 0.121° | 0.589 ft, 0.097° | 0.080 ft, 0.011° | 0.043 ft, 0.006° |
| c172x, 60 s glide | 0.470 ft, 0.077° | 0.182 ft, 0.076° | 0.025 ft, 0.010° | 0.013 ft, 0.005° |
| f16, 40 s glide | 8.094 ft, 0.086° | 0.318 ft, 0.019° | 0.085 ft, 0.002° | 0.071 ft, 0.001° |

- **The step.** Each halving of the step halves the differences in attitude, and those in height until a few hundredths of a foot. So they come from the integrators, which are not the same in both programs.
- **The Earth.** The f16 flies 6 km in 40 s, and a round Earth falls away by 3 m until there. That, and its rotation, is what the first two columns differ by.
- **The air.** JSBSim's air is 7.5e-6 to 8.8e-6 denser. With that density here, the f16 is at 0.024 ft instead of 0.071 ft in the last column. For the courier it makes hardly a difference.
- What is left of the height of the courier, a hundredth of a foot, was not followed further.

## Risks / Trade-offs

- [Behaviour at the first step and at reset is subtle] → compared with JSBSim step by step for each component.
- [Speed: the control system of the F450 takes more than half of a step with Euler, and the goal of 5 times JSBSim is missed] → the operations are a flat list, so copies of numbers can be left out or batches run side by side later; [measured](../../../docs/benchmarks.md#with-control-systems-and-electric-motors).
