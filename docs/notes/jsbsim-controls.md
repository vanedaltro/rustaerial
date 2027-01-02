# Control systems of JSBSim

How the sections `flight_control`, `autopilot` and `system` work, in our own words. Observed with JSBSim 1.3.3, and read in `src/models/FGFCS.cpp`, `src/models/flight_control/` and `src/input_output/FGPropertyValue.cpp` at commit `66f7fafc` (tag `v1.3.3`). `conformance/references/controls_with_jsbsim.py` compares what follows from it, step by step.

## Order

Whatever their order in the file, all `system` sections run first, then the first `autopilot`, then the first `flight_control`. In these, `function` elements without a type (or `pre`) run first, then all channels, then the functions of type `post`. Within a channel, components run in the order of the file. Each gives its output at once, so a later component sees the new value and an earlier one the value of the run before.

A run comes in the middle of a step: after the motion and the air, before the aerodynamics, the ground and the engines. So a system sees some values of the present step and others of the step before:

| What a system reads | How old it is |
|---|---|
| position, attitude, velocity over ground, turn rates, air, time | of this step |
| angle of attack, speeds through the air, `aero/`, `flight-path/`, forces, torques, accelerations | one step old |
| `accelerations/N*`, `n-pilot*`, `a-pilot*`, `forces/load-factor` | two steps old |

What is late is zero in the first run.

## The start

`run_ic` goes through all models twice with a timestep of zero, and the aircraft stands still. So the control system has already run twice before the first step: a component that counts its runs shows 2, and 3 after the first step. What a component calls its timestep is the usual one even then. Only `simulation/dt` is zero.

## Channels

- `execrate="4"`: the channel runs in both runs of the start, then in the steps 4, 8 and so on. The time between two runs of its components is four steps. What is after the point is left out, and with less than 1 it runs in every step. But the time between two runs is the timestep times the number as it is written: with 0, time stands still for filters, integrators, kinematics and rate limits, and with -2 it runs back.
- `execute="a/property"`: while it is zero, the channel does not run, and does not count steps either. With `execrate="3"` and off in the steps 6 and 7, it runs in step 3 and then in step 8.
- A channel that does not run leaves all its outputs as they are.

## Names

- A component without a folder in its name is in `fcs/`, in small letters, with `-` for each space: `Pitch Trim Sum` is `fcs/pitch-trim-sum`. With a folder, the name stays as it is.
- A component writes each `output` and then its own name. Several can write one property, and some have neither name nor output.
- A minus before the name of an input changes the sign.
- A name that nothing defines ends the program at the first run.
- Functions and tables in a component can have names too.
- `fcs/steer-pos-deg[i]` turns a wheel. The command `fcs/steer-cmd-norm` does so too, and the last one that writes wins. A wheel that is free ignores both.

## Parts that several components have

- **`clipto`** with `min` and `max`, which can be properties. If `max` is below `min`, nothing is limited. With `type="cyclic"`, a value outside comes in again on the other side.
- **`delay`** in seconds, or in runs with `type="frames"`. It is rounded down. The output of a delay of *n* runs is that of *n* - 1 runs before, because the ring is read after it moved on. Only sensors, actuators and switches have one. It begins with zeros.

## Components

- **`summer`**: the sum of all inputs and `bias`.
- **`pure_gain`**: input times `gain`. **`scheduled_gain`** also times a table.
- **`fcs_function`**: the function, times the first input if there is one.
- **`actuator`**: in this order, each only if it is there: failure to zero, failure to one end, lag, limit of the rate, dead band, hysteresis, bias, delay, failure by sticking, `clipto`. In the first run, the lag, the limit of the rate and the hysteresis begin at their input. Nothing in it moves while it sticks. A failure to the end goes to the end on the side of the input. Without a complete `clipto`, both ends are zero, so the input becomes zero. `saturated` tells whether the output is at an end; an end of zero does not count.

## What is different here

- JSBSim runs the control system at the beginning of a step, after the motion. We run it at the end of the step, on the motion just reached. This is the same order, and the state between two steps has what JSBSim shows after `run()`.
- We do the two runs of the start in the first step, and not before, because whoever sets up a flight still changes the state.
- A named function in a control system is a number that is computed when its turn comes. JSBSim computes it again for each reading.
- A wheel that a control system steers ignores `fcs/steer-cmd-norm`, as the system would write over it in the next step anyway.
- A name that a control system reads and nothing defines is a number that starts at zero, with a warning. Of the 59 published aircraft, `L17`, `Pterosaur`, `dr1`, `f104`, `fokker50` and `fokker100` have such names. JSBSim loads them too, but ends at the first step. In functions of other parts such a name stays an error.
- A channel without `execute` gets a switch of ours, `channel/<name>/execute`, so that each can be replaced. JSBSim has none there.
- A delay in seconds is counted again in steps when a simulation with another timestep begins, and its ring begins with zeros. That is as if JSBSim had loaded the file with this timestep.
- An `execrate` below 1 means 1 here, also for the time. Where that matters, there is a warning. None of the 59 published aircraft has such a channel.
- A `deadband_width` or `hysteresis_width` of an actuator below zero counts as zero here, with a warning. In JSBSim such a dead band moves the output away from the input by half of the width.
- All delays of an aircraft together can have a million numbers. JSBSim has no limit.
- We limit every number that is kept to 1e38 in size, because states have only finite numbers.
