# First flight

From installation to a hovering quadcopter in a few minutes. You need no Rust knowledge, but you need Rust itself, because there is no ready-made program yet.

A test runs every command on this page and compares what it prints. `...` stands for what can be different for you.

## Install

[Install Rust](https://rustup.rs), then get rustaerial and build it:

```sh
git clone https://github.com/vanedaltro/rustaerial
cd rustaerial
cargo install --locked --path crates/rustaerial-cli
```

Cargo puts the program `rustaerial` where your terminal finds it. All commands are the same on Linux, macOS and Windows.

```sh
rustaerial --version
```

```text
rustaerial ...
```

## Look at a model

[`examples/quadrotor.xml`](../examples/quadrotor.xml) is a quadcopter of 1.2 kg. Is the file right?

```sh
rustaerial check examples/quadrotor.xml
```

```text
examples/quadrotor.xml is valid: 1 body, 1 joint, 4 actuators, 4 rotors, 1 battery, 3 sensors
```

If a file has something without an effect, a warning says where.

What does it need to hover?

```sh
rustaerial inspect examples/quadrotor.xml
```

```text
quadrotor: 1 body, 1 joint, 4 actuators, 4 rotors, 1 battery, 3 sensors
  mass       1.2 kg
  step       0.002 s
  to hover   --set "actuator/*/control=2.943" --settle-rotors
...
```

Control values are thrusts in newtons here. The weight is 1.2 kg · 9.81 m/s² = 11.772 N, and each of the four rotors carries a quarter of it. `inspect` finds such a value if the same one for all actuators keeps the vehicle still.

## Hover

Copy the line from `inspect` into a flight of five seconds:

```sh
rustaerial run examples/quadrotor.xml --seconds 5 --set "actuator/*/control=2.943" --settle-rotors
```

```text
State after 5 s:
  body/chassis/position          ... 1  ... m
...
  battery/pack/charge_left       0.993424
  sensor/accel/value             ... m/s2
  sensor/gyro/value              ... rad/s
  sensor/baro/value              101313 ... Pa

Flew 5 s in 2500 steps with 1 copy and 1 thread. It took ... s, ... times real time.
```

The drone began at a height of 1 m, the third number of its position, and still is there. The battery has 99.3 % of its charge left. The accelerometer and the gyroscope show small numbers besides the 9.81 m/s² of hovering, because the example gives them the errors of a common part.

`--set` changes any value, by its path. The `*` stands for all names, here those of the four motors. The quotes keep your terminal from reading it as names of files. `--settle-rotors` starts with rotors that already turn; without it, the drone sinks until they do.

## Change something

A camera makes the drone heavier. The file stays as it is:

```sh
rustaerial run examples/quadrotor.xml --seconds 2 --set "actuator/*/control=2.943" --settle-rotors --set body/chassis/mass=1.5
```

```text
State after 2 s:
  body/chassis/position          0 0 0.0199782 ... m
...
Contacts, with the force on the second body:
  body/world  body/chassis  at ... 0 0 0.736 N
  body/world  body/chassis  at ... 0 0 0.736 N
  body/world  body/chassis  at ... 0 0 0.736 N
  body/world  body/chassis  at ... 0 0 0.736 N

First touch: body/world with body/chassis (shape/floor with shape/@1)
...
```

Its thrust is still that for 1.2 kg, so it sank and now lies on the floor, on the four corners of its frame. They carry what the rotors do not: 0.3 kg · 9.81 m/s² = 2.943 N, a quarter each. The floor is a little soft, so the height is 0.02 mm less than half of the frame. If a touch is a crash in your task, add `--set contact/mode=detect`: the run then names the first touch, but nothing holds the drone.

What does it need now?

```sh
rustaerial inspect examples/quadrotor.xml --set body/chassis/mass=1.5
```

```text
...
  mass       1.5 kg
  step       0.002 s
  to hover   --set "actuator/*/control=3.67875" --settle-rotors
...
```

Which other values are there? Look for a word:

```sh
rustaerial inspect examples/quadrotor.xml battery
```

```text
...
battery/pack/charge_left ... Share of its charge that is left, from 0 to 1 (read only)
...
battery/pack/capacity           5400          C    How much charge it holds
battery/pack/resistance         0.012         Ohm  Its internal resistance
```

## Record a flight

This writes the height and the speeds of the rotors to a file, 50 times per simulated second. The rotors stand still at first, so you can see the drone sink:

```sh
rustaerial run examples/quadrotor.xml --seconds 2 --set "actuator/*/control=2.943" --record flight.csv --rate 50 --value body/chassis/position/z --value "rotor/*/speed"
```

```text
...
Recorded 101 rows with 7 columns to flight.csv
```

Any spreadsheet opens `flight.csv`. With a name that ends with `.parquet`, the file is smaller and faster to read, for example in Python. An existing file is only replaced with `--overwrite`.

## Read a sensor

A sensor is a value like any other. This records what the gyroscope shows, with a fixed offset of 0.1 rad/s about x and without its other errors:

```sh
rustaerial run examples/quadrotor.xml --seconds 1 --set "actuator/*/control=2.943" --settle-rotors --set "sensor/gyro/bias=0.1 0 0" --set "sensor/gyro/bias_deviation=0 0 0" --set "sensor/gyro/noise_density=0 0 0" --record gyro.csv --value sensor/gyro/value
```

```text
...
  sensor/gyro/value              0.100135 0 0 ... rad/s
...
Recorded 101 rows with 5 columns to gyro.csv
```

The offset is not quite 0.1, because the sensor tells only steps of 0.001065 rad/s apart, its `resolution`. `rustaerial inspect examples/quadrotor.xml gyro` lists all of its settings. One of them is `fault`: with `--set sensor/gyro/fault=dropped` nothing new arrives.

## Take a picture

This draws the drone after two seconds, without a window:

```sh
rustaerial render examples/quadrotor.xml --output drone.png --seconds 2 --set "actuator/*/control=2.943" --settle-rotors
```

```text
Drew drone.png with 1280 by 720 pixels, after 2 s
Drawn by ...
```

It needs a graphics card, or on Linux the package `mesa-vulkan-drivers`, which draws with the processor. If the model has cameras, `--camera` looks through one of them.

To watch the drone while it flies, go back in time, or fly it yourself, use [the desktop app](viewer.md).

## When something is wrong

Save this as `broken.xml`:

```xml broken.xml
<mujoco>
  <worldbody>
    <body name="ball" pos="0 0 1">
      <freejoint/>
      <geom size="0.1" mas="0.5"/>
    </body>
  </worldbody>
</mujoco>
```

```sh
rustaerial check broken.xml
```

```text
broken.xml:5:24: error: <geom>: unknown attribute 'mas'; did you mean 'mass'?
```

You get the file, the line, the position in the line, the element, and what was probably meant. For scripts, `--json` works with every command, and the exit code says what happened: `rustaerial --help` lists them.

## Next

- `rustaerial run --help` shows everything that a flight can have, with examples.
- [The terminal app](terminal.md) and [the desktop app](viewer.md) show a flight, let you fly and change it, and go back in time.
- [Learning to fly](learning.md) trains a policy in Python.
- [From CAD to a model](cad-import.md) makes a model of your own drone from a STEP, glTF, STL or OBJ file.
- [Model format](model-format.md) explains the `<aerial>` block of the example, for a drone of your own.
- The same file opens in [MuJoCo](https://mujoco.org), and hovers there with the same control values.
- `rustaerial bench examples/quadrotor.xml` measures how fast your machine is. [Benchmarks](benchmarks.md) has our numbers.
- In Rust, begin with the documentation of the crate `rustaerial`: `cargo doc --open -p rustaerial`.
