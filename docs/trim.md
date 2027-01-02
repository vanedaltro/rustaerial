# Steady flight and linear models

Which controls let a vehicle hover, cruise or turn, where that is possible at all, and how it moves around such a flight. The commands are `trim`, `sweep` and `linearize`. Python and [assistants](assistants.md) have the same three, with the same numbers.

## Find a steady flight

In a steady flight no speed changes. Without more words, it is a hover:

```sh
rustaerial trim examples/quadrotor.xml
```

```text
A steady state:
  height           1 m
  speed            0 m/s
...
  m1               2.943 N
  m2               2.943 N
  m3               2.943 N
  m4               2.943 N
It takes 118.622 W
```

Name what you want, in SI units and radians, or with another unit:

```sh
rustaerial trim examples/quadrotor.xml speed=8 "climb angle=20 deg"
rustaerial trim examples/quadrotor.xml speed=8 "bank=30 deg"
rustaerial trim examples/aircraft/sailplane/sailplane.xml --keyframe launch --kind glide speed=25
```

| Word | What it does |
|---|---|
| `speed=8` | This number is given |
| `tilt_servo=0..1.6` | This number is found between the two limits |
| `height`, `speed`, `climb angle`, `track`, `angle of attack`, `sideslip`, `bank`, `turn rate`, `pull-up rate` | The flight. Bank is about the path, and a turn with a bank gets the turn rate that fits |
| The name of an actuator or a joint, `joint tilt` if both have the same, or a value of an aircraft | The controls |
| `--kind` | `glide` has no engine, `ground` is at rest on the wheels. `longitudinal`, `full`, `turn` and `pull-up` are the modes of JSBSim |
| `--speed-of ground` | The speed over the ground instead of that in the air |

Thrusts, the surfaces and throttles of an aircraft, and the attitude are found without asking. Everything else stays as it is at the start, such as a servo that is not named.

The search takes the wind of the model as it is, lets rotors, batteries and filters come to rest, and keeps an autopilot on. A [controller](model-format.md#controllers) for rotors is switched off.

## Choose between many

A tilt-rotor can fly at one speed with many tilts. `--prefer power` looks for the one that needs the least power; without it, the answer nearest to the start counts:

```sh
rustaerial trim examples/tilt_rotor.xml speed=14 tilt_servo=0..1.6 --prefer power --output cruise.json
```

```text
A steady state:
...
It takes 20.3237 W

Wrote this start to cruise.json
```

The search for the least power begins from many places, since a bad tilt can lie between two good ones. That is no proof: a sweep over the tilt shows whether there is a better one.

`examples/tilt_rotor.xml` is a small model of our own, with a wing from two tables and front rotors that tilt.

## Begin a flight there

The file is a start for the same model. It works with `run`, `render`, `inspect`, `bench` and `tui`, and for another trim:

```sh
rustaerial run examples/tilt_rotor.xml --start cruise.json --seconds 1
```

`rustaerial tui examples/tilt_rotor.xml cruise.json` shows it in the terminal, and `rustaerial-studio` takes the same two files. A `--set` counts more than the file.

A steady flight is not always a stable one. Without a controller, the smallest disturbance grows in most vehicles with rotors. [The modes](#a-linear-model) say how fast.

## When there is none

The answer then has the nearest state, what is left of the accelerations, and what is in the way. The exit code is 1:

```sh
rustaerial trim examples/quadrotor.xml speed=60
```

```text
There is no steady state; at the nearest, the forward acceleration is ... at its upper limit of 8.000:
...
```

Not every *no* is final. The search begins at the start of the model and at eight more points, and then tries each number at other places. If you think that there is a flight, begin nearer to it with `--start` or `--set`.

## Where flight is possible

A sweep looks at every point of a grid. This is the corridor of a transition: which speeds are possible with which tilt, if the hull may pitch by 10°:

```sh
rustaerial sweep examples/tilt_rotor.xml "angle of attack=-10..10 deg" --over "tilt_servo=0..40:5 deg" --over speed=0..20:11 --output corridor.csv
```

```text
35 of 55 points have a steady flight
Possible values of speed:
  tilt_servo 0 rad (0 deg)          0 m/s to 20 m/s
  tilt_servo 0.174533 rad (10 deg)  0 m/s to 20 m/s
  tilt_servo 0.349066 rad (20 deg)  8 m/s to 20 m/s
  tilt_servo 0.523599 rad (30 deg)  12 m/s to 20 m/s
  tilt_servo 0.698132 rad (40 deg)  20 m/s to 20 m/s

Wrote all points to corridor.csv
```

`0..20:11` are 11 values from 0 to 20. The table has a row for each point, with all controls, or with the limit that is in the way. Let each axis begin with an easy value, because the search goes on from there. The result does not depend on the number of threads.

## A linear model

```sh
rustaerial linearize examples/aircraft/sailplane/sailplane.xml --keyframe launch --kind glide speed=25 --output glide.npz
```

```text
A linear model in continuous time with 12 states, 3 inputs and 12 outputs
...
Its modes, the slowest first:
...
Wrote it to glide.npz
```

It is `x' = A x + B u` and `y = C x + D u`, where `x`, `u` and `y` are counted from the steady flight. NumPy reads the file, with names and units beside the matrices. One that ends with `.mat` is for MATLAB. `--state`, `--input` and `--measure` choose some, `--sampled 0.01` is for a controller that works 100 times per second, and `--steps 1` goes over steps of the simulation, with everything that filters remember. `--no-trim` takes the start as it is.

- It holds for small motions only. The answer says so if a state is at a corner of the forces, where no linear model is right.
- There are at most 600 states. With `--steps`, all of the model count, also if you choose some.
- A motor whose controller is told a thrust or a speed has a state too: the speed of its rotor, with a lag of half a timestep. Speeding up, it turns the vehicle the other way. Without this state, the model loses that yaw.
- A mode that is gone after one step has no finite growth or frequency: `null` in JSON, `-inf` and `inf` in Python.

## In Python

```python
import numpy as np
import rustaerial

drone = rustaerial.Simulation(rustaerial.example("tilt_rotor.xml"))
cruise = drone.trim({"speed": 14, "tilt_servo": (0, 1.6)}, prefer="power", begin=True)
print(cruise.is_steady, cruise.numbers["tilt_servo"], cruise.power)
drone.run(1.0)  # begins in the cruise, because of `begin`

linear = drone.linearize({"speed": 14, "tilt_servo": 0.6})
print(linear.a.shape, linear.states, linear.modes[-1].damping)

corridor = drone.sweep(
    {"tilt_servo": np.radians([0, 10, 20, 30]), "speed": np.linspace(0, 20, 11)},
    {"angle of attack": (-0.17, 0.17)},
)
print(corridor.is_steady)
```

Without a steady flight, `is_steady` is false and `message` says why. Ctrl-C ends a long sweep. `Simulation(model, start="cruise.json")` begins with a file of the command.

## With an assistant

The [server](assistants.md) has the tools `trim`, `linearize` and `sweep`. Their arguments have the words of the command line:

```json trim
{
  "model": "model-1",
  "flight": { "numbers": ["speed=14", "tilt_servo=0..1.6"], "prefer": "power" },
  "begin": true
}
```

With `begin`, the next `run` starts there.

## Episodes that begin in a steady flight

The term `start_trim` of a [learning task](learning.md#what-differs-between-episodes) lets each episode begin in a cruise, a climb or a turn, with the control values for it:

```python
import rustaerial

task = {
    "model": str(rustaerial.example("tilt_rotor.xml")),
    "action": "motor",
    "random": [
        {
            "term": "start_trim",
            "numbers": {"speed": [6, 16]},
            "find": {"tilt_servo": [0, 1.6]},
            "prefer": "power",
            "points": 6,
            "heading": [-3, 3],
        }
    ],
    "observation": ["attitude", "velocity", "turn_rate", "last_action"],
    "time_limit": 10,
}
batch = rustaerial.Batch(task, envs=64)
batch.step(batch.observations[:, :, -5:])  # the last action: four rotors and the servo
```

| Setting | What it does |
|---|---|
| `numbers` | What is given: a number, or `[low, high]` for a range. Without it, a hover |
| `find` | Numbers to find between two limits |
| `points` | How many values each range has, 5 without it. All combinations must be steady, and there may be 1000 |
| `kind`, `prefer` | `flight` or `glide`; `nearest` or `power` |
| `heading` | Turns the whole flight |

The flights are found once, when the environments are made. Each episode takes one of them, which costs nothing in a step. The place is not changed, except for a `height` in `numbers`. What the policy sees as its last action at the start holds the flight, if the action gives motor thrusts. Other terms, such as `wind` or `mass`, do not change the flights, so the vehicle then begins a little beside one.

## How far to trust it

- A flight is *steady* when what is left of each acceleration is below 1e-9 of its scale. It is steady for the model, with the forces that the model has.
- Glides and modes are compared with JSBSim, and corridors with a calculation by hand. [The notes](notes/jsbsim-trim.md) have the numbers.
- Only the vehicle is steady, and not what it carries. If a rope or an equality ties it to a body that moves in another way, the answer says so, and is no steady state. So `examples/slung_load.xml`, whose load falls at first, has none.
- Engines that burn fuel have no effect yet, so such aircraft can only glide.
- A vehicle on ball joints, such as one that carries a load on a chain of them, cannot be trimmed.
