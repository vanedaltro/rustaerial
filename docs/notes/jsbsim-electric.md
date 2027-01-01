# Electric engines and propellers of JSBSim

How `brushless_dc_motor` and a `propeller` with fixed blades work, in our own words and equations. Observed with JSBSim 1.3.3, and read in `src/models/FGPropulsion.cpp`, `FGFCS.cpp` and `src/models/propulsion/` (`FGBrushLessDCMotor`, `FGPropeller`, `FGThruster`, `FGForce`) at commit `66f7fafc` (tag `v1.3.3`). `engine.rs` in the `aircraft` folders and `propulsion.rs` of the reader follow this note, and `conformance/references/power_with_jsbsim.py` compares them.

## The motor

It has four numbers, and all are needed: the speed constant *K* in revolutions per minute for each volt, the resistance *R*, the current *I₀* that friction takes, and the largest voltage *U*. With the throttle position *s* and the speed *n* of the propeller:

- current *I = (s U - n/K) / R*. It is below zero if the propeller turns faster than the voltage would turn it, and then the motor brakes.
- torque *M = (I - I₀) / K*, with *K* in radians per second for each volt. Friction is always against the rotation. At rest it takes the whole current, up to *I₀*.
- power *P = M ω*.

The battery is ideal, and nothing empties it. The ratio of a gear changes only the speed that is shown as that of the engine.

## The propeller

Let *D* be the diameter, *J = v / (n D)* the advance ratio with *n* in revolutions per second, and *v* the velocity of the hub through the air along the shaft, with the turning of the aircraft. Two tables give *C_T(J)* and *C_P(J)*, and `ct_factor` and `cp_factor` multiply them.

- thrust *T = C_T ρ n² D⁴* along the shaft
- power that the air takes *P_A = C_P ρ n³ D⁵*
- speed *I_xx dω/dt = (P - P_A) / ω*, with one step of Euler's method, and never below zero
- torque on the aircraft: that of the motor in the other direction, which is not the torque of the air while the speed changes
- gyroscopic torque on the aircraft: *-Ω × h* with *h = I_xx ω* along the shaft and *Ω* the turning of the aircraft

`sense` 1 turns clockwise as seen from behind, and -1 the other way. Only its sign counts. With a `version` up to 1.0 in the `propeller`, or without one, the gyroscopic torque has the wrong sign, and such files count on that.

The shaft points forward, and `orient` turns it: `pitch` 90 degrees lets it point up. Thrust and torques act at the `location`.

**Near rest** the quotients have limits: below 0.01 revolutions per second, *J* is *v / D* and the air takes the power of that speed. Below 0.01 rad/s the torque on the aircraft is the power divided by 0.01 rad/s, and the speed changes as if *ω* were 1 rad/s. The motor has at least the power of 0.0001 revolutions per minute. So a propeller needs some steps to begin.

`p_factor` moves the place of the thrust. Tables with a second input belong to blades that turn in the hub.

## Order

Before the channels of each run, `fcs/throttle-pos-norm[i]` gets the number of `fcs/throttle-cmd-norm[i]`. A control system that writes the position therefore wins.

The engines come after the control systems and before the aerodynamics. All forces of a step are those of the speed at its start; the new speed is there at its end. In the two runs of the start, time stands still, and so do the propellers. Since the aircraft moves before the forces are computed, the first step of the aircraft is one without a change of the speed.

## What is different here

- We compute the forces at the start of a step and then move. So our first step leaves the speed as it is, and all later ones change it. Then the forces are the same in both programs. What is shown as speed after a step is that of the step before in JSBSim.
- With Runge-Kutta 4, the speed stays the same within a step.
- Files name pounds and feet with exact factors, as everywhere here.
