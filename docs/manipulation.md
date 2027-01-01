# Ropes, grippers and loads

How a model carries something. All of it is MuJoCo's XML with its meaning; [the table of what is supported](mjcf-support.md#equalities-and-tendons) has the differences.

| Model | What it shows |
|---|---|
| [`slung_load.xml`](../examples/slung_load.xml) | A load on a rope |
| [`arm_drone.xml`](../examples/arm_drone.xml) | An arm with three joints and a gripper with two fingers, which one motor moves |
| [`suction_drone.xml`](../examples/suction_drone.xml) | A suction cup on a spring |
| [`formation.xml`](../examples/formation.xml) | 32 drones |

This lets the second and the third one take a box of 0.2 kg and put it down a metre away. [The controller](../crates/rustaerial-env/examples/pick_and_place/carrier.rs) is a list of places and a speed in proportion to the way that is left:

```sh
cargo run --release -p rustaerial-env --example pick_and_place
```

## Ropes

A rope can have two forms.

**A tendon with a greatest length** costs least. It does nothing until it is straight, and then it only pulls. It goes through everything.

```xml
<tendon>
  <spatial range="0 0.8">
    <site site="hook"/>
    <site site="eye"/>
  </spatial>
</tendon>
```

**A chain of small bodies** hangs down, bends and can touch things. Each link is a body in the one before, with a ball joint, and the load is in the last one:

```xml
<body name="link1" pos="0 0 -0.05">
  <joint type="ball" damping="1e-5"/>
  <geom type="capsule" fromto="0 0 0 0 0 -0.1" size="0.003" mass="0.0004"/>
  <body name="link2" pos="0 0 -0.1">
    <joint type="ball" damping="1e-5"/>
    <geom type="capsule" fromto="0 0 0 0 0 -0.1" size="0.003" mass="0.0004"/>
    <!-- and so on -->
  </body>
</body>
```

In both forms, a load of 0.2 kg swings 1 m below a fixed point with the period of the closed form: 0.06 % longer with the tendon, and 0.17 % shorter with a chain that has 2 % of the mass of the load. [A test](../crates/rustaerial-format/tests/format/ropes.rs) does this with all integrators, lets a load fall into a slack rope, and measures the next table.

### How heavy a load can be

What limits it is the lightest thing that the rope pulls at, such as a ring between two ropes or a link of the chain. The table says how many times heavier than that the load can be, if the rope is to get at most 1 % longer and the load to swing ten times. Each was tried with the given ratio and with the one in the last column, with all integrators.

| Rope | Step | Works with | Fails with |
|---|---|---|---|
| Tendon | 2 ms | 20 | 50: 2.4 % longer |
| Tendon with `solreflimit="0.004 1"` | 2 ms | 200 | 1000: 2.6 % longer |
| Chain with links of 10 cm | 2 ms | 500 | 5000: numbers are not finite |
| Chain with links of 10 cm | 0.5 ms | 5000 | 50,000: numbers are not finite |

- A limit is a spring that is as stiff as the lightest thing allows, so a tendon gets longer in proportion to the ratio. The first number of `solreflimit` is its time in seconds and should be at least two steps.
- Nothing light is between a drone and a load on one rope, so there the ratio does not matter.
- Light links under a heavy load swing fast, and a step has to be shorter than that. Another integrator does not help.
- A chain that catches a falling load is pulled more than ten times as hard. Such a fall needed steps of 0.2 ms with a ratio of 500.

## Take and release

A `connect` or `weld` holds two bodies together while it is active. It can begin inactive, and take a body where it is:

```xml
<equality>
  <!-- The hook is 10 cm below the middle of the drone. -->
  <weld name="hook" body1="drone" body2="load" relpose="0 0 -0.1 1 0 0 0" active="false"/>
</equality>
```

```python
simulation.attach("equality/hook")
simulation.release("equality/hook")
```

In Rust these are `Session::attach` and `Session::release`, or `Simulation::attach` and `CopyMut::set_equality`. Nothing jumps, and no memory is needed. On the command line, `equality/hook/active` can be set like other values; it then pulls the body to the place that the file gives.

- The forces act at the place on `body1` that `relpose` gives. Put it where the hook is, near the load. Without `relpose` it is where the file has the load.
- Letting go adds no force and changes no speed. With `integrator="RK4"` the momentum of all then stays to 1e-9. Euler and `implicitfast` change that of bodies that turn and have joints, or a centre of mass beside their origin, whether they let go of something or not: that of a drone with an arm by about 3e-5 of its value in a second, in MuJoCo too.
- Taking hold keeps the momentum along the way as well, but the angular momentum changed by about 1e-4 of its value in our test while a soft `weld` stopped a load, and as much in MuJoCo. A smaller `solref` makes it less.

## Grippers

**Fingers** hold by friction. What helps, as in `arm_drone.xml`:

- `cone="elliptic"` with `impratio="10"`, so that the box does not creep out of the fingers.
- One motor for both fingers, and a `joint` equality that lets the second one follow.
- A `position` actuator with a `forcerange`, which presses with this force on whatever is between the fingers.

**Suction** is an `adhesion` actuator of a body. It pulls at everything that the shapes of this body touch, in proportion to its control value, and does nothing without contact. A spring behind the cup lets the drone press softly.

## Fly and learn

[Learning to fly](learning.md#carry-and-fly-together) has tasks for a slung load, for a box and for a formation. An action can move the tools too, with `tools = true`.

The desktop app, the terminal app and pictures show tendons. The part of a rope that lies on a cylinder or a sphere is not drawn.
