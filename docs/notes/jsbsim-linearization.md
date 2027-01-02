# Linear models of JSBSim

What `FGLinearization` of JSBSim does, in our own words, and why its numbers differ from others. Read in `src/initialization/FGLinearization.cpp` and `src/math/FGStateSpace.cpp` at commit `66f7fafc` (tag `v1.3.3`), and measured with that version. `conformance/references/linear_with_jsbsim.py` compares our linear models with it.

## What it has

- States: airspeed, angle of attack, pitch, pitch rate, the speeds of up to four propellers, sideslip, roll, roll rate, heading, yaw rate, latitude, longitude and altitude. In feet and radians.
- Inputs: the commands for throttle, aileron, elevator and rudder. The outputs are the states.
- The rates of the states are what the model computes for the moment. For propellers, latitude and longitude they come from a difference.
- Slopes come from a central difference of fourth order with four points. The step is 1e-4 for everything, in the unit of each state.

## Where its numbers are not what one would expect

- **All engines start.** Each evaluation switches on magnetos and fuel, and lets the propulsion settle. An aircraft that glides with its engine off gets a propeller that turns and brakes: 826 rpm and -115 N for the c172x at 41 m/s. To compare a glide, the script gives a copy of the aircraft an engine without power on a thruster without a propeller.
- **An engine has to exist.** It asks the first one for its kind. An aircraft without any, such as our sailplane, ends the program.
- **The rate of the angle of attack is one run late.** Aerodynamic forces can depend on it, and so it depends on itself. JSBSim takes the value of the run before, which is not at its end. For the c172x the lift from it is ρ S c C / (4 m) = 1.0 percent of the rate itself, with C = 1.7. So each number in the row of this rate is 1.0101 times what it is at the end, and the pitch acceleration follows it. This moves the fast pitching mode by 0.4 to 0.5 percent. With the accelerations of more than two runs, nothing of it is left.
- **The step does not fit the state.** 1e-4 rad crosses the corner of a table that is nearer than that. At 70 knots the c172x has an angle of attack of 0.06978, and one of its tables has a row at 0.06981.
- **Places** are on a round Earth that turns, and a change of the angle of attack keeps the path and not the pitch.

## What is left

With differences of JSBSim's accelerations that avoid the points above, over a ball so large that it is nearly flat:

| Aircraft | Largest distance of an eigenvalue | Why |
|---|---|---|
| c172x, 70 to 100 knots, no thrust | 8e-6 | the density of JSBSim is 8.8e-6 higher |
| our sailplane, 22 to 45 m/s | 9.8e-5 | the same, and JSBSim takes 1.35594 kg m² for a slug ft², which is 9.0e-5 too much; the sailplane has its inertia in kg m² |

JSBSim's own matrices for the c172x have eigenvalues within 5.2e-3 of ours.

Actuators with a lag, a rate limit or a hysteresis do not arrive while time stands still. The script takes these out of the copy, because our trim and our linear models in continuous time have them at their end.
