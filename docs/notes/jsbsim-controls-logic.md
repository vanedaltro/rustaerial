# Switches, scales, kinematics and waypoints of JSBSim

What these components of control systems do, in our own words. [jsbsim-controls.md](jsbsim-controls.md) says how control systems run, and what all components have in common. Observed with JSBSim 1.3.3, and read in `src/models/flight_control/` and `src/math/FGCondition.cpp` at commit `66f7fafc` (tag `v1.3.3`). The files `a-*.xml` in `conformance/jsbsim/controls` compare all of it, step by step.

## `aerosurface_scale`

Brings its input from the numbers of `domain` to those of `range`, then times `gain`.

- Without a `domain`, or if that lacks `min` or `max`, it is from -1 to 1.
- Usually zero stays zero, and each side has its own factor: the end of the range divided by that of the domain. Nothing is limited at the ends.
- With `zero_centered` as exactly `0` or `false`, it is one straight line through both ends.
- Many aircraft have flaps with a domain from 0 to 30. An input below zero then has no number in JSBSim (NaN). Ours gives zero.

## `deadband`

Zero while the input is at most half of `width` away from zero, else what is beyond that, times `gain`. The width can be a property. If it is negative, the input below is looked at first.

## `switch`

The value of the first `test` that is true, else that of `default`, else zero. Values can be properties, also its own output, which then holds.

- A test has one condition in each line: a property, a comparison and a number or property, with spaces between them. Tabs do not count. Comparisons are `==`, `!=`, `<`, `<=`, `>`, `>=`, or `eq`, `ne`, `lt`, `le`, `gt`, `ge`, all in small or all in large letters.
- All must be true, or one with `logic="OR"`. Tests can be in tests. Other attributes, such as `LOGIC`, have no effect.
- A test that is written wrongly, or has no value, is left out with a message. An unknown property ends the program.
- A `delay` comes before the limits, and begins with zeros, not with the default.

## `distributor`

Has no output. Each `case` gives values to properties, one after the other, if its `test` is true or it has none. With `type="exclusive"`, a case whose test is true takes their turn from all later ones that have a test. Those without one always run. A later test sees what an earlier case wrote. The properties must be there already, and a test that is written wrongly is an error here.

## `kinematic`

Moves to its input through the positions of its `setting` elements. The `time` of each is how long the way from the one before takes, so each part has its own speed. That of the first one has no effect.

- The input is first taken times the last position, unless there is a `noscale`, and then limited to the first and last position.
- It starts from what its first output has, which is after `clipto`. So whatever else writes there moves it too, and its two runs at the start count.
- If a step is longer than what is left of a part, the rest of it goes on with the speed of the next one.
- A time of zero jumps: not to the end of that part, but to the goal, also through parts that take time. The `f16` has such a part.
- A `gain` is in the description of JSBSim, but has no effect.
- JSBSim reads beyond its list if positions fall, or if something moves the output above the last position. Ours refuses the first, and goes back with the last speed after the second.

## `angle`

From `source_angle` to `target_angle`, from minus half a turn to half a turn, positive if the target is further. The units `DEG` and `RAD` count only in large letters.

JSBSim takes the arc cosine of the product of both directions. Near zero that is not exact: two equal angles can be 1.5e-8 rad apart. Ours takes the arc tangent, which is exact everywhere, so small angles differ by more than 1e-9 of their size: at 1e-3 rad by 2e-10, at 1e-4 rad by 2e-8, and never by more than 2e-8 rad.

## `waypoint_heading` and `waypoint_distance`

The shortest way on the ellipsoid of the Earth, at height zero, from the source to the target. JSBSim asks GeographicLib for it. Ours solves the same equations, which are in C. F. F. Karney, *Algorithms for geodesics*, Journal of Geodesy 87, 2013. At 4278 pairs of places, also at the poles, on the equator and nearly halfway round, both lengths were at most 0.14 µm apart.

- The heading is in radians or `DEG`, from -180 to 180 degrees. The distance is in feet or `M`.
- A degree at the input is 0.017453293 rad for these two and `angle`, which is 2.8e-8 of its size too much. At the output it is exact. We do the same.
- A latitude beyond 90 degrees ends JSBSim. With that degree, 90 itself is beyond. Ours stops only the copy.
- If both places are the same, or exactly opposite, all headings are right. Which one comes out depends on the last digit in both programs.

## After a reset

`reset_to_initial_conditions` of JSBSim empties delays, and gives every `property` that the file declares its number in the file again, also if something else was set before the first flight. Then the two runs of the start follow. An output that no `property` declares keeps what the flight before left: a `kinematic` goes on from where it was, and a sum that adds to itself goes on counting. Our reset begins anew for these too, like a new program: all numbers are again those of the first flight, to the last bit.
