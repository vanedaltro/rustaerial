# Landing gear and external forces of JSBSim

What `ground_reactions` and `external_reactions` do, in our own words and equations. Observed with JSBSim 1.3.3, and read in `src/models/FGLGear.cpp`, `FGGroundReactions.cpp`, `FGSurface.cpp`, `FGAccelerations.cpp`, `FGExternalForce.cpp`, `FGExternalReactions.cpp` and `src/models/propulsion/FGForce.cpp` at commit `66f7fafc` (tag `v1.3.3`). `ground.rs` and `external.rs` in the three `aircraft` and `jsbsim` folders follow this note.

Forces are positive here when they push the aircraft away from the ground. *n* is the direction up from the ground.

## Points

A `BOGEY` is a wheel on a strut. A `STRUCTURE` is a bare point, and so is every other type. Points are numbered in the order of the file, both kinds together.

Each is at a place of the unloaded aircraft. When that place is below the ground by *d*:

- A strut can only move along its own up axis *s*, which `orientation` turns. Its roll, pitch and yaw are those of the aircraft as seen from the strut, so a strut is turned the other way than an aircraft with the same angles. It is pressed in by *c = d / (s·n)*. If *s·n* is not above zero, it is not pressed in.
- A bare point gives way along *n*, so *c = d*. Its orientation has no effect.

So the ground acts at the point that is left on its surface. That point moves with *v*, the velocity of the body there. The strut is pressed in with the speed *ċ = -v·n*, and a strut divides that by *s·n* too. Its size is at most *c* divided by the step, because within one step nothing can have come further.

## Springs

*F = k c + b ċ*, and never below zero. `damping_coeff` is *b* while the strut is pressed in, `damping_coeff_rebound` while it comes out; without the second both are the same. With `type="SQUARE"` the square of the speed counts, with its sign.

Without these numbers there is no force. JSBSim's source means a bare point to have a spring and a damping of the empty weight then, but the weight is not known yet when it reads the contact, so both are zero. Its friction is 1 if the file has none, and that of a wheel is 0.

A `strut_force` holds a function that gives the whole force in pounds, in the other direction: negative pushes the aircraft up. It sees how far and how fast this strut is pressed in now.

The ground pushes along *n* with *N = F / (s·n)* at a strut, and *N = F* at a bare point.

## Wheels

The rolling direction is the forward axis of the strut, turned about its up axis by the steering angle, positive to the right, and laid flat on the ground.

- The slip angle is that between the velocity of the contact point and the rolling direction, positive when it goes to the right. Below 0.001 ft/s it stays as it was.
- Along the rolling direction friction is at most *N* times the rolling friction, and brakes add their position times the difference between static and rolling friction.
- Across it, friction is at most *N* times the coefficient of a table `CORNERING_COEFF` at the slip angle in degrees. Without a table it is Pacejka's formula, *y = D sin(C atan(Bx - E(Bx - atan Bx)))* (E. Bakker, L. Nyborg and H. B. Pacejka, *Tyre Modelling for Use in Vehicle Dynamics Studies*, SAE 870421), with B = 0.06 for each degree, C = 2.8, D the static friction and E = 1.03.
- `ground/static-friction-factor` multiplies the part of the brakes and the friction across, `ground/rolling_friction-factor` the rolling friction.

Brake groups are `LEFT`, `RIGHT` and `CENTER`; `NOSE` and `TAIL` are the same as `CENTER`.

**Steering.** `max_steer` in degrees, times `fcs/steer-cmd-norm`, is the steering angle. The sum has no limit. With 360 degrees, or `castered`, the wheel turns by itself into the direction in which its contact point moves. That needs more than 0.1 ft/s.

**Retraction.** A `retractable` wheel acts only if its position is above 0.99. The position is `gear/gear-pos-norm`; while that is 1, the own one of the wheel in `gear/unit[i]/pos-norm`.

A wheel in the air turns slower by 13 ft/s each second. This is only shown, as the speed along the forward axis of the strut.

## Friction

A bare point that moves faster than 0.001 ft/s is held against its motion by at most dynamic friction times *N*. Slower, static friction holds it. Like the friction of a wheel, it then acts along two directions on the ground, each with its own limit.

Friction is not a spring. Its sizes are found together from all other forces on the body, so that the points would stand still after one step if the limits allow it (E. Catto, *Iterative Dynamics with Temporal Coherence*, 2005, projected Gauss-Seidel). So an aircraft with brakes stands and does not creep. Let *v* and *ω* be velocity and angular velocity in body axes, *a* and *ω̇* how fast these numbers change with all other forces, and *h* the step. For a point *r* away from the centre and a direction *u*, each size *λ* is changed until

*u·(a + v/h + (ω̇ + ω/h) × r + Σ of what all λ add) = 0*, or *λ* is at a limit.

The sizes of the step before are the first guess. The sum of all friction has only one solution, however it is divided among the wheels.

## The ground

- `ground/solid` at zero is water: wheels touch nothing, but bare points act as before.
- `ground/bumpiness` has no effect: the bumps depend on a place on the ground that only FlightGear sets.
- `ground/maximum-force-lbs` has no effect: it is compared with a force of the other sign.

## Other forces

A `force` is *size times direction* at a `location`. The direction is made one long when the file is read, and can be changed to any vector later. The size comes from a function, or else from the property `magnitude`, which begins at zero. A `moment` is the same without a place.

| `frame` | Axes of the direction |
|---|---|
| `BODY`, or none | Forward, right, down |
| `LOCAL` | North, east, down |
| `WIND` | Along the path through the air, and across it to the right and down |
| `INERTIAL` | Axes that do not turn with the Earth. `add-planet-model` brings them |

All `force` elements come before all `moment` elements. Two with the same name share their properties.

## What differs here

- A wheel that is retracted touches nothing. JSBSim keeps what it was before.
- `fcs/steer-pos-deg[i]` shows the steering angle and cannot be set. Setting it is what a control system does, so `add-flight-control` brings that.
- The position of the wheels: JSBSim never looks at the own position again once `gear/gear-pos-norm` was different from 1.
