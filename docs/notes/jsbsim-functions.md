# Functions, tables and aerodynamics of JSBSim

What they compute, in our own words. Observed with small files in JSBSim 1.3.3, and read in `src/math/FGFunction.cpp`, `FGTable.cpp`, `FGTemplateFunc.cpp`, `FGPropertyValue.cpp`, `FGModelFunctions.cpp` and `src/models/FGAerodynamics.cpp` at commit `66f7fafc` (tag `v1.3.3`). The code in `crates/rustaerial-model/src/aircraft`, `crates/rustaerial-flight/src/aircraft` and `crates/rustaerial-format/src/jsbsim` follows this note.

## Functions

A function holds one value or operation, and maybe a description. A value is `value` (`v`), `property` (`p`), `table` (`t`) or `pi`. A minus before the name of a property turns its sign.

| Operations | Inputs | What is special |
|---|---|---|
| `sum` `product` `difference` `avg` `min` `max` | 2 or more | With one input, they give that input. `min` and `max` leave out what is not a number |
| `quotient` `fmod` | 2 | Infinite if the second is zero |
| `mod` | 2 | Both are cut to whole numbers first. The sign is that of the first. By zero, the result differs between processors |
| `pow` `atan2` | 2 | `atan2` has y first |
| `sqrt` | 1 | Minus infinity below zero |
| `ln` `log2` `log10` | 1 | Minus infinity at zero and below |
| `exp` `sin` `cos` `tan` `asin` `acos` `atan` `abs` `floor` `ceil` | 1 | Angles are in radians |
| `toradians` `todegrees` | 1 | |
| `integer` `fraction` | 1 | The parts before and after the point, both with the sign of the input |
| `sign` | 1 | 1 at zero |
| `roundmultiple` | 1 or 2 | The nearest multiple of the second, or of 1. Halves go away from zero |
| `lt` `le` `gt` `ge` `eq` `nq` | 2 | 1 or 0 |
| `and` `or` | 2 or more | They stop at the first input that decides |
| `not` | 1 | |
| `ifthen` | 3 | Only the chosen one of the last two is computed |
| `switch` | 2 or more | The first is a number from 0, rounded to the nearest. It chooses one of the others |
| `interpolate1d` | 5 or more, odd | The first is looked up in the pairs that follow, by halving. The ends are held |
| `random` | none | Normal, with the attributes `mean` and `stddev`, normally 0 and 1 |
| `urandom` | none | Uniform from `lower` to `upper`, normally -1 and 1 |
| `rotation_alpha_local` `rotation_beta_local` `rotation_gamma_local` | 6 | See below |
| `rotation_bf_to_wf` `rotation_wf_to_bf` | 7 | See below |

What is true has the size 1 and what is false 0, both within 1e-9. Anything else ends the program, and so does a `switch` whose first input is negative or too large.

### Rotations

All angles are in degrees. The axes are x forward, y right, z down. A wind frame with the angles alpha, beta and gamma has in the body the axes

    X = (cos a cos b, sin b, sin a cos b)
    Y = (-sin a sin g - cos a sin b cos g, cos b cos g, cos a sin g - sin a sin b cos g)
    Z = X x Y

`rotation_bf_to_wf` has a vector, the three angles and a number from 1 to 3. It gives that coordinate of the vector in the wind frame, the scalar product with X, Y or Z. `rotation_wf_to_bf` goes back. Both count gamma the other way around than the formulas above: use -gamma in them. This was found by comparing numbers.

The other three have the three angles in one body, and then roll, pitch and heading of a second body, as seen from the first. They give the angles of the same wind frame in the second. With X and Y turned into its axes:

    alpha = atan2(Xz, Xx)
    beta  = atan2(Xy, sqrt(Xx^2 + Xz^2))
    gamma = atan2(cos alpha Yz - sin alpha Yx, cos beta Yy - sin beta (cos alpha Yx + sin alpha Yz))

If the second x axis is at a right angle to X, within 1e-9, alpha is 0.

### Names

- A function with a name makes a property. It is computed once per step, and keeps its value until the next. Who reads it before its turn gets the value of the step before. In the first step it is computed for that reader.
- An operation or table inside a function can have a name too. It has no turn of its own: it is computed when somebody reads it, with what its inputs are then.
- `copyto` names a property that must exist and gets the same value.
- `type="template"` makes a function of one input, `#`. `<property apply="name">` applies it to a property.

## Tables

`independentVar` names the input for the rows, columns or tables, in its attribute `lookup`. Without the attribute it is the rows.

- Two numbers in each line are a table with one input.
- If the first line has one number fewer than the others, it has the columns, and each other line starts with its row.
- Several `tableData`, each with a `breakPoint`, have one input more. Each can have its own rows and columns. They can be nested for a fourth input and more.

All rows, columns and break points must rise. Beyond an end, the value there is used. Between, interpolation is linear: first between rows, then columns, then tables.

## Aerodynamics

The forces act at the reference point `AERORP`, and the torques are added. Two sets of axes do not go together, neither for the forces nor for the torques:

| Forces | Axes | Positive |
|---|---|---|
| `DRAG` `SIDE` `LIFT` | wind | aft, right, up |
| `AXIAL` `SIDE` `NORMAL` | body | aft, right, up |
| `X` `Y` `Z`, with `frame` `BODY` or without | body | forward, right, down |
| `X` `Y` `Z`, with `frame` `STABILITY` or `WIND` | as said | aft, right, up, as for `DRAG` and `LIFT` |

| Torques | Axes | Positive |
|---|---|---|
| `ROLL` `PITCH` `YAW`, with the same `frame` | as said, `BODY` without | right wing down, nose up, nose right |

The values are pounds and foot-pounds, whatever `unit` says. JSBSim only warns of a mixture and takes the first set. We refuse it, because the forces would point in a wrong direction.

- If an axis is there twice, the last one counts. The functions of the first keep their names.
- `apply_at_cg="true"` lets a force act at the centre of mass.
- `aero_ref_pt_shift_x` has a function that moves the reference point aft, as a share of the chord.

The order of a step is:

1. `aero/cl-squared`, the square of the lift coefficient. It has the lift of the step before, but the dynamic pressure of now. Below 1 lbf/ft2 it keeps its value.
2. All functions in the section without a `type`, in the order of the file. `aero/alpha-wing-rad`, `aero/bi2vel`, `aero/ci2vel`, `aero/qbar-area` and the two values of the stall come after them, so here they are those of the step before.
3. The stall: from `alphalimits`, `systems/stall-warn-norm` is ten times what the angle of attack has above 85 % of `max`, as a share of it. From `hysteresis_limits`, `aero/stall-hyst-norm` becomes 1 above `max` and 0 below `min`, and stays in between.
4. The functions of the three forces, in the order of the table above and not of the file. Then the forces in body axes are known, still without those at the centre of mass.
5. The shift of the reference point, and the functions of the three torques.
6. The functions with `type="post"`.

Who reads a force before its time gets that of the step before. Only `forces/fwx-aero-lbs`, `fwy` and `fwz` are set to zero between 3 and the end of 5, so functions of an axis read zero.

## What differs here

- Where JSBSim ends the program because of a condition or a `switch`, the value is not a number. If a force depends on it, the flight of that copy ends with an error.
- All inputs are computed, also those that are not chosen. That changes no result.
- `min` and `max` of inputs of which none is a number are not a number. JSBSim has infinity there.
- Random numbers depend on the seed of the simulation, the copy and the step. So they repeat, and there is one for each step. `seed` has no effect.
- `rotation_beta_local` gives 90 degrees at a right angle. JSBSim has 1.57 there, which is 90 degrees in radians. `rotation_gamma_local` at -90 degrees has the sign that fits the angles next to it.
- An operation with a name that is read before its turn is computed for that reader, and then not again in the same step.
- An unknown operation is an error. JSBSim leaves it out.
