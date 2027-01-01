# A step of JSBSim

How JSBSim moves an aircraft through a step, in our own words. Observed with JSBSim 1.3.3, and read in `src/models/FGPropagate.cpp` and `src/initialization/FGInitialCondition.cpp` at commit `66f7fafc` (tag `v1.3.3`). `conformance/references/glide_with_jsbsim.py` measures what follows from it.

## Order

A step is 1/120 s without other orders. First the state moves with the accelerations of the step before. Then the air, the systems, the aerodynamics, the ground and other forces follow, and from these the accelerations. So the forces are always those of the present state, and what a part needs of a later one is from the step before.

| What moves | How, without other orders |
|---|---|
| Angular velocity and attitude | Explicit Euler |
| Velocity | Adams-Bashforth with 2 steps |
| Position | Adams-Bashforth with 3 steps |

The state is that in axes which do not turn with the Earth. The Earth is the ellipsoid of WGS 84 and turns; gravity has the term J2 and gets weaker with the height.

Commands that are set after the start take a few calls until they move a surface, because the control system runs before the aerodynamics and passes them on part by part. In a comparison, the integration has to be suspended for these calls. Otherwise the first steps fly with other controls, which made up to 3 degrees of heading in a minute.

## What is different here

We have the methods semi-implicit Euler, Runge-Kutta 4 and implicit. Explicit Euler adds energy to a fast oscillation and semi-implicit Euler does not, so the two are apart by more than each is from the exact motion. In glides of 60 s with 120 steps per second, the largest differences from JSBSim were:

| Aircraft | Runge-Kutta 4 | Euler |
|---|---|---|
| sailplane, ours | 0.11 ft, 0.027 degrees | 0.40 ft, 0.059 degrees |
| `c172x` | 0.39 ft, 0.059 degrees | 1.73 ft, 0.295 degrees |
| `c310` | 0.31 ft, 0.025 degrees | 0.76 ft, 0.025 degrees |
| `sgs126` | 0.49 ft, 0.048 degrees | 1.12 ft, 0.088 degrees |

So aircraft of JSBSim begin with Runge-Kutta 4.

The world is flat and stands still until `add-planet-model`. What this makes shows when JSBSim gets another planet, and both programs small steps:

| Planet of JSBSim, steps of 1/960 s | `c172x` | `c310` |
|---|---|---|
| A ball of the size of the Earth that stands still | 0.034 ft, 0.010 degrees | 0.225 ft, 0.003 degrees |
| One 1000 times as large, which is nearly flat | 0.025 ft, 0.007 degrees | 0.032 ft, 0.002 degrees |

On a round Earth, level flight follows a curve. At 110 knots that takes 5e-5 of the weight, and the `c310` lies 0.2 ft elsewhere after a minute.

The Earth turns below an aircraft by its rate times the sine of the latitude. At 47 degrees north this is 0.18 degrees in a minute. There the heading of the `c172x` was 0.163 degrees apart, and on the large ball that stands still 0.007 degrees. So the limit of 0.1 degrees for a minute holds near the equator, and further north only with a planet that turns.

What is left is the density of the air, which is 8.8e-6 higher in JSBSim, and the error of the smaller steps.
