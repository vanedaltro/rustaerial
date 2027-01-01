# Initial conditions of JSBSim

What an `initialize` file means, in our own words and equations. Observed with JSBSim 1.3.3, and read in `src/initialization/FGInitialCondition.cpp`, `src/models/FGAuxiliary.cpp` and `FGPropagate.cpp` at commit `66f7fafc` (tag `v1.3.3`). `crates/rustaerial-format/src/jsbsim/start.rs` follows this note.

The file is in the folder of the aircraft. Nothing in the aircraft names it: a script or the user does. The attribute `version` is 1 or 2, and 1 if it is missing.

The position is that of the centre of mass.

## Place

- `elevation` is the height of the ground above sea level.
- `altitude` and `altitudeAGL` count from the ground, along the vertical of the ellipsoid. `altitudeMSL` is the distance from the centre of the Earth, without that of the sea level below. The two kinds of height differ by less than 6e-6 of the height. In version 1 the first of `altitude`, `altitudeAGL`, `altitudeMSL` counts, in version 2 the first of `radius`, `altitudeAGL`, `altitudeMSL`.
- `radius` is a distance from the centre of the Earth, but JSBSim takes it before the latitude. It subtracts the radius of the equator, 6378137 m, and keeps the result as the height above sea level when the latitude follows. So a radius of 20930000 ft is a height of 4354 ft at every latitude. At 47 degrees the distance then is 20892385 ft. Starts here do the same. `x`, `y` and `z` are not changed so.
- `latitude` is seen from the centre of the Earth, unless it has the type `geod` or `geodetic`.

## Version 1

The elements do not count in the order of the file, but in this one. Each works on what those before it left. *v* is the velocity over ground.

| Element | What it does |
|---|---|
| `phi`, `theta`, `psi` | The attitude: roll, pitch and heading. In radians without a unit |
| `ubody`, `vbody`, `wbody` | Replaces the part of *v* along that axis of the body |
| `vnorth`, `veast`, `vdown` | The same for axes of the ground |
| `vc`, `vt`, `mach` | Makes *v* so long and keeps its direction. Without a velocity so far, it is along the nose. `vc` is the calibrated airspeed |
| `gamma` | `roc` with the sine of this angle times the speed |
| `roc` | Climbs so fast. Speed, heading, roll and angle of attack stay, and pitch and sideslip follow |
| `vground` | *v* is level and along the heading, with this speed |
| `alpha` | The angle of attack. *v*, heading and roll stay, and pitch and sideslip follow |
| `beta` | The sideslip. *v*, roll and angle of attack stay, and pitch and heading follow |
| `vwind`, then `winddir` | Speed and direction of the wind. The direction is where it goes to |
| `hwind` | Wind against the heading. It replaces what was there along this line |
| `xwind` | Wind to the right of the heading. It replaces what was there along this line |

Without a unit, speeds are in knots except those along axes and `roc`, which are in ft/s, and `gamma`, `alpha`, `beta` and `winddir` are in degrees.

Wind comes last and does not change *v*. So `vc`, `vt` and `mach` are speeds over ground too: with wind, the airspeed at the start is another one.

`vc` and `mach` follow the air of JSBSim. It has a molecular weight of 28.9645 kg/kmol, and that of the U.S. Standard Atmosphere, 1976, is 28.9644. So at the same height its speed of sound is smaller by the root of the ratio, and its pressure is that share of sea level to the power of the ratio. Starts here use the same two numbers and agree within 1e-6. The air of the flight is ours.

The equations for pitch. Let *(a, b, c)* be *v* in axes along the heading, to the right and down, *r = √(a² + c²)*, and *χ = θ + atan2(c, a)*. After the turns by *θ* and *φ* the angle of attack is *α* if

*cos φ cos α sin χ - sin α cos χ = b sin φ cos α / r*.

It has two solutions, and the one counts that flies forward. Without a solution the element has no effect.

For a sideslip, *f* is the direction that *α* and *β* give in body axes, turned back by the roll, times the speed. The turns by pitch and heading must turn *v* into *f*. So across the heading *v* has *f₂*, which gives the heading, and the rest in the vertical plane gives the pitch.

## Version 2

`position`, `orientation`, `velocity` and `attitude_rate` have an attribute `frame` and three numbers `x`, `y`, `z`, or `roll`, `pitch`, `yaw`. What is missing is zero. Without a unit they are in ft, rad, ft/s and rad/s.

| Frame | Axes |
|---|---|
| `ECI` | From the centre of the Earth, and do not turn with it |
| `ECEF` | The same, but turn with the Earth. A position can have latitude, longitude and height instead |
| `LOCAL` | North, east and down at the position |
| `BODY` | Those of the body |

`planet_position_angle`, or `earth_position_angle`, is how far the Earth has turned from the first to the second, and `planet_rotation_rate` how fast it turns. Velocities count over ground: in `ECI`, what the Earth does there is taken off. An angular velocity in `LOCAL` is relative to axes that stay level, so the turn of the vertical along the path is added.

## What has no effect here

`running` needs engines, `trim` and `targetNlf` need `add-trim-and-linearization`.
