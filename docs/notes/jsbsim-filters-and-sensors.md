# Filters, controllers, actuators and sensors of JSBSim

What these components of a control system compute, in our own words. Observed with JSBSim 1.3.3, and read in `src/models/flight_control/` at commit `66f7fafc` (tag `v1.3.3`). [jsbsim-controls.md](jsbsim-controls.md) has the order in which things run, and what all components share. `conformance/references/controls_with_jsbsim.py` compares them step by step.

In the formulas, *h* is the time between two runs of the component, *x* its input, *y* its output before `clipto`, and a number after them says how many runs ago: *x1* is the input of the run before.

## Filters

All come from a transfer function with Tustin's rule, which puts 2/h (1 - z)/(1 + z) in the place of *s*, where *z* delays by one run. So with constant coefficients they are exact for what goes in straight lines between two runs.

| Element | Transfer function | Recurrence |
|---|---|---|
| `lag_filter` | c1 / (s + c1) | (2 + h c1) y = h c1 (x + x1) + (2 - h c1) y1 |
| `washout_filter` | s / (s + c1) | (2 + h c1) y = 2 (x - x1) + (2 - h c1) y1 |
| `lead_lag_filter` | (c1 s + c2) / (c3 s + c4) | (2 c3 + h c4) y = (2 c1 + h c2) x + (h c2 - 2 c1) x1 + (2 c3 - h c4) y1 |
| `second_order_filter` | (c1 s² + c2 s + c3) / (c4 s² + c5 s + c6) | the same rule, with x2 and y2 |

- Coefficients can be properties, and are then those of the present run. All of them must be there: JSBSim crashes without one.
- **The first run does not look at the input.** It takes it as zero, so a filter begins at rest at zero and not at its input. A step that is there from the start goes through the filter from the second run on.
- What the filter remembers is not limited by `clipto`.

## Controllers

`pid`, with `kp`, `ki` and `kd`, which are zero if they are not there, and can be properties.

- The sum is kp x + I + kd D. With `type="standard"` it is kp (x + I + kd D).
- D is (x - x1) / h, or the property in `pvdot`. At the start x1 is zero, so a controller begins with a jump.
- I grows in each run by ki h times what the `type` of `ki` says:

| Type | |
|---|---|
| `rect` | x |
| `trap` | (x + x1) / 2 |
| `ab2`, and everything else | (3 x - x1) / 2 |
| `ab3` | (23 x - 16 x1 + 5 x2) / 12 |

- `trigger` is a property. While it is not zero, I does not grow. While it is below zero, I also becomes zero, and then *x2* of the next run is zero too, but *x1* is not. What is smaller than a millionth counts as zero.
- I is not limited by `clipto`.
- The property `initial-integrator-value` below the name of the controller sets I when it is written. It always reads as zero.

`integrator` is the same with `c1` in the place of `ki`, and with `trap` if `c1` has no type.

## Actuators

`actuator` is in [jsbsim-controls.md](jsbsim-controls.md).

`linear_actuator` turns an input that jumps back after each turn, such as a heading from 0 to 360, into one that goes on.

- It remembers the input that it took last, and how many turns there were. Its output is gain × (bias + input taken + module × turns).
- It takes the input if this is at least `hysteresis` away from the last one. If the change is also at least `rate` × `module`, it was a jump: one turn more if the input fell, one less if it rose.
- A change of at most `rate` × `module` sets the direction. A `versus` of 1 lets only a rising input through, and -1 only a falling one. What goes the other way moves the zero of the input, so that only steps in one direction add up. What is after the point in `versus` is left out, so 0.9 means both ways, although the manual says that 0.5 is enough. From a property, 2 and more are like 1. As a number in the file, 2 lets nothing through.
- While `set` is below 0.5 it takes nothing. While `reset` is at least 0.5, all is zero.
- `lag` comes last, and begins at zero.
- Without a number: `module` 1, `hysteresis` 0.1, `rate` 0.3, `gain` 1, `bias` 0, `lag` 0. A `module` below zero becomes 1, a `rate` that is not above 0 and at most 1 becomes 0.5, and the other two become zero.
- It has neither `clipto` nor `delay`.

## Sensors

`sensor` has an input. In this order, each only if its number is there and not zero:

1. `lag`: a lag filter that begins at zero.
2. `noise`: a random number in each run, times this. With `distribution="GAUSSIAN"` the random number is normal with standard deviation 1, and otherwise uniform from -1 to 1. With `variation="ABSOLUTE"` it is added, and otherwise the value is multiplied by 1 plus it.
3. `drift_rate`: a drift that grows by this in each second, also by *h* in the first run.
4. `gain`.
5. `bias`.
6. `delay`.
7. `malfunction/fail_low` and then `malfunction/fail_high`: minus and plus infinity, while the property is above zero.
8. `quantization`: limits the value to `min` and `max`, and rounds it down to one of 2^`bits` steps. If this element has a name without a folder, the number of the step is under it in `fcs/`. If the name has a folder, nothing gets the number.
9. `clipto`.

While `malfunction/fail_stuck` is above zero, nothing of this happens, and the output stays as it is.

The others have no input. What they measure goes through the same list.

- **`gyro`**: the angular velocity in rad/s.
- **`accelerometer`**: what it feels in ft/s² at its `location`: all forces but the weight, divided by the mass, plus what the turning of the body adds there. The angular velocity is that of this step. Forces, angular acceleration and centre of mass are those of the step before, and zero in the first run. The mass is there from the start.
- **`magnetometer`**: the magnetic field in nT. JSBSim has a model of the year 2005 that it moves on to the date of the computer, so that the result depends on the day. It takes the place where the aircraft was when the file was loaded, and then that of each thousandth run.

`axis` says which axis they measure, X without one. `orientation` turns their axes: first by `yaw`, then by `pitch`, then by `roll`.

## What is different here

- **After a reset, everything begins anew,** as after loading. In JSBSim, the drift of sensors and the turns of linear actuators go on, and the lag, the rate limit and the hysteresis of an actuator begin at zero instead of at their input. Everything else begins anew there too.
- Infinite numbers are 1e38 instead, also within a run.
- Random numbers are others, with the same distribution. They follow from the seed of the simulation, the copy and the step, as all random numbers here. `randomseed` below the name of a sensor can be written, and has no effect.
- **Magnetometers** show the World Magnetic Model of 2025 that our other magnetometers have, and it changes evenly with the distance from the origin of the world. A file of JSBSim has no date, so it is the beginning of 2025, and not the day of the computer. `earth/year` changes it. In an aerial block, the year is that of its `place`, and without one the field is `magnetic` of the MuJoCo option. At latitude and longitude zero, both models differ by 1 % (ours in 2025, that of JSBSim in 2027).
- `initial-integrator-value` is I itself, so it can also be read.
- A missing coefficient, a filter whose lower coefficients are all zero, and a quantization without room between `min` and `max` are errors.
- `malfunction/` properties of sensors show what was written. In JSBSim they show 1 or 0.
