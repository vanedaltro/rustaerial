# Units and axes

All numbers of the tools are in SI units, and each has its unit beside it or at the end of its
name. Only the files allow others.

## In the file

- MuJoCo's part has plain numbers in SI units, and no unit may stand behind them. Its **angles are
  degrees**, such as `range="0 90"` of a joint, unless the file has `<compiler angle="radian"/>`.
- The `<aerial>` block can have a unit behind the number: `diameter="24 cm"`, `kv="920 rpm/V"`,
  `resistance="12 mOhm"`. **Without one it is SI**, also where that is unusual: `capacity="1.5"`
  is 1.5 coulomb, not 1.5 Ah, and an angle is in radians.
- Gravity is 9.81 m/s2 downwards if `<option>` has no `gravity`.

## In the tools

- Angles are radians and speeds of rotation rad/s. 1 rad/s is 9.55 rpm.
- `list_values` shows the unit of each value and whether it can be changed.
- A control value has the meaning of its motor in the file: newtons for a `<motor>` with a gear
  of 1, unless the rotor has `command="speed"` (rad/s) or `command="throttle"` (0 to 1).

## Axes

- The world: z is up. For a vehicle, x is forward and y is left.
- An attitude is a quaternion with the real number first: `1 0 0 0` is upright. Turning against
  the clock, seen from the tip of the axis, is positive: a positive turn about y lowers the nose.
- `velocity` of a body is along the axes of the world, `angular_velocity` along those of the body.
  The description in `list_values` says it for each value.
- `spin` of a rotor is seen from where its thrust points to: `cw` turns with the clock. The body
  is turned the other way, so half of the rotors of a drone turn each way.
- The thrust points along z of the site of the rotor.
