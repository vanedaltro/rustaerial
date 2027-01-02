# Trim of JSBSim

How JSBSim looks for a steady state, in our own words. Read in `src/initialization/FGTrim.cpp` and `FGTrimAxis.cpp` at commit `66f7fafc` (tag `v1.3.3`), and observed with JSBSim 1.3.3. `modes/mod.rs` of `rustaerial-analysis` follows this note, and `conformance/references/trim_with_jsbsim.py` compares both programs.

## Modes

Each mode is a list of pairs: an acceleration that has to vanish, and the one control that is moved for it.

| Mode | Number | Pairs |
|---|---|---|
| longitudinal | 0 | vertical: angle of attack; forward: throttle; pitch: pitch trim |
| full | 1 | the same, and sideways: bank; roll: aileron; yaw: rudder |
| ground | 2 | vertical: height; pitch: pitch angle; roll: bank |
| pull-up | 3 | as full, but the load factor in the place of the vertical acceleration; also the angle between nose and track: sideslip |
| custom | 4 | any pairs, only from C++ |
| turn | 5 | as full, but sideways: sideslip |

What is not in the list stays as the initial conditions have it, with these rates:

- The load factor *n* of a pull-up is `ic/targetNlf`, and the pitch rate is *g (n - cos γ) / V*. The load factor is the lift alone in multiples of the weight.
- In a turn, the heading changes by *g tan φ / V*, with the bank *φ* of the start. The three rates of the body are the parts of that.
- All other modes begin with rates of zero.

The limits are 0 to 1 for the throttle, -1 to 1 for surfaces, 30° for the sideslip, 30° around the start for the bank, 80° for the path, and those of the file for the angle of attack, or else -5° to 20°.

## Method

One pair after the other is solved alone, by false position between two values of its control. This begins again until all accelerations are small in the same pass, 60 times at most. Small is 0.001 ft/s², 0.0001 rad/s² and 0.00001 of the load factor.

While it runs, actuators let their input through: no lag, no limit of the rate and no hysteresis. So nothing remembers the evaluation before.

If a control cannot make its acceleration zero, the trim fails. The text output says for which pair, but not which limit is in the way or how near it came.

## What it leaves

In the cases of our script it leaves, in the accelerations that have to vanish:

| Case | ft/s² | rad/s² |
|---|---|---|
| electric aircraft, straight | 4e-4 to 5e-4 | 3e-8 |
| the same in a turn with a bank of 0.5 rad | 1e-4 | 4e-5 |
| the same in a pull-up with a load factor of 1.5 | 8e-2 | 4e-9 |
| F450 on the ground | 7e-4 | 6e-5 |
| c172x on its wheels | 7e-4 | 2e-6 |

Ours leaves less than 1e-12 in all of them, and both put the controls and angles to the same places within 2e-5 of their range, but for the steady pull-up of ours, which is another flight and 3e-4 away. So its trim is good enough to fly, but not as a reference for an exact state. A few things are more than rounding:

- **A pull-up is not steady.** The load factor leaves out the part of the thrust across the path, here 0.25 % of the weight. That is the 0.08 ft/s² above.
- **Gliders cannot be trimmed.** The code can move the path if no throttle helps, but nothing switches that on, neither the property `simulation/do_simple_trim` nor Python. The trims of the c172x with its engine off and of the sgs126 fail, with the message that the forward acceleration cannot be trimmed.
- **Light propellers of electric engines get a wrong thrust.** JSBSim lets the engine run up with steps of half a second. Where the propeller needs less time than that, its speed swings until it is zero. With its own file, the F450 has 0 rpm and a thrust of 107 lbf for each motor then. The speed at the end does not depend on the inertia, so our script gives the propeller a hundred times as much in both programs.
- **On a large ball, places are rounded** to a micrometre, which a stiff wheel feels as more than 0.001 ft/s². The ground trim of the F450 fails there, so the script uses a ball of the size of the Earth for it.

There are other classes for trims beside this one, among them a search by simplex. They are not built into version 1.3.3.

## How we compare

Gliders and the F450 in the air have no reference in JSBSim's own trim. For them, the script looks for the place where JSBSim's accelerations are zero, by Newton's method in the same numbers. This is exact in both programs, and what is left is the density of the air, of which JSBSim has 8.8e-6 more: 2e-6 of the range for the c172x at 80 knots, and 5e-6 in the worst case.

## What differs here

- All equations are solved together, in 64 bit, to 1e-9 m/s² and rad/s². It does not matter who is the partner of whom.
- There can be more controls than equations, and then a preference chooses.
- If there is no steady state, the answer is the nearest one, with what is in the way.
- **The pull-up is steady.** It asks for no vertical acceleration, and the load factor follows. The pair of JSBSim is there too, as `Vanish::LoadFactor`.
- **An aircraft without an engine that we simulate glides:** the path takes the place of the throttle. With an engine the throttle stays, also at its limit, because then the answer should say so.
- **The path stays** when the bank is moved. In JSBSim the pitch stays then, and the path changes a little.
- The angle between nose and track is one to the path through the air, which differs in wind.
- The ground mode looks up to 40° away for pitch and bank, since it does not lay the aircraft on its wheels first. It is at rest, whatever speed the start has.
- The bank of a flight is a turn about its path. That of JSBSim, `phi`, is one about the nose. They differ with a sideslip or an angle of attack; `Measure::Roll` is that of JSBSim, and the turn mode keeps it.
