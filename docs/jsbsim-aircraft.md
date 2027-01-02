# Aircraft of JSBSim

rustaerial opens the aircraft files of [JSBSim](https://jsbsim.sourceforge.net): an XML file that begins with `<fdm_config>`, with the files that it names. They work wherever a model works: in the program, in [the desktop app](viewer.md), in [the terminal app](terminal.md), in Python and for [assistants](assistants.md).

A test runs every command on this page and compares what it prints. `...` stands for what can be different for you.

**What flies so far:** the mass, the air, the landing gear, external forces, control systems with all components, and electric motors (`brushless_dc_motor`) with propellers whose blades are fixed. Other engines, gas cells, scripts and outputs have no effect yet; a warning names each, with the change that brings it. So gliders and electric aircraft fly as in JSBSim, and those with a fuel engine glide with it off. [The list](jsbsim-parity.md) has every feature.

## A first flight

[`examples/aircraft/sailplane`](../examples/aircraft/sailplane/sailplane.xml) is a sailplane of our own, with a start in `launch.xml` beside it.

```sh
rustaerial check examples/aircraft/sailplane/sailplane.xml
```

```text
examples/aircraft/sailplane/sailplane.xml is valid: 1 body, 1 joint, 0 actuators, 0 rotors, 0 batteries, 0 sensors
```

Initial conditions take the place of a keyframe, so `--keyframe` names their file:

```sh
rustaerial run examples/aircraft/sailplane/sailplane.xml --keyframe launch --seconds 60
```

```text
State after 60 s:
  body/sailplane/position          -520.5... -620.1... 444.2... m
...
Flew 60 s in 7200 steps with 1 copy and 1 thread. It took ... s, ... times real time.
```

After a minute in a gentle turn, it is 56 m lower. Without `--keyframe`, an aircraft begins on the equator at sea level, without speed.

To look at it, use `rustaerial-studio examples/aircraft/sailplane/sailplane.xml`, or draw a picture:

```sh
rustaerial render examples/aircraft/sailplane/sailplane.xml --keyframe launch --output sailplane.png
```

The files of JSBSim have no shapes. What you see is a sketch of the wing and tail from `metrics`, with a ball at each contact point: dark for wheels, orange for the rest. Nothing touches these shapes.

## Values have two names

Every value has the name and unit that it has in JSBSim, and one in SI units:

```sh
rustaerial inspect examples/aircraft/sailplane/sailplane.xml elevator
```

```text
aircraft/sailplane/fcs/elevator-angle  0  rad  A number that stays until it is changed
fcs/elevator-pos-rad                   0  rad  A number that stays until it is changed
fcs/elevator-pos-deg                   0  deg  A number that stays until it is changed
fcs/mag-elevator-pos-rad               0  rad  A number that stays until it is changed (read only)
```

Both can be set and recorded. In a model with several aircraft, the names of JSBSim stand below `aircraft/<name>/jsbsim/`. Control surfaces stay where they are put, because this aircraft has no control system: set `fcs/elevator-pos-rad`, not `fcs/elevator-cmd-norm`. [With a control system](#an-aircraft-that-flies-itself) it is the other way round.

```sh
rustaerial run examples/aircraft/sailplane/sailplane.xml --keyframe launch --seconds 20 --set fcs/elevator-pos-deg=-1 --record flight.csv
```

A parachute is a force against the path through the air. It is open when its magnitude, in pounds, is above zero:

```sh
rustaerial run examples/aircraft/sailplane/sailplane.xml --keyframe launch --seconds 20 --set external_reactions/parachute/magnitude=100
```

In Python:

```python
from rustaerial import Simulation, example

flight = Simulation(example("aircraft/sailplane/sailplane.xml"), keyframe="launch")
flight.run(60)
print(flight["position/h-sl-ft"])
```

## An aircraft that flies itself

[`examples/aircraft/courier`](../examples/aircraft/courier/courier.xml) is a small electric aircraft of our own. Its control system holds the pitch, the roll and the speed that it is told. Here it flies a turn:

```sh
rustaerial run examples/aircraft/courier/courier.xml --keyframe launch --seconds 20 --set hold/roll-rad=0.4
```

```text
State after 20 s:
  body/courier/position          -51.4... 10.6... 124.7... m
...
```

- **Commands** are numbers that the control system reads, such as `hold/roll-rad` here, or `fcs/elevator-cmd-norm` in most published aircraft. Set them as any other value, also while it flies.
- **Outputs**, such as `fcs/elevator-pos-rad`, are written at the end of each step. What you set lasts for one step. They show the value of the file until the first step.
- **Failures** are values too: `fcs/elevator/malfunction/fail_stuck=1` lets this actuator stick, and `fail_zero` and `fail_hardover` are beside it.

A channel can be replaced while all others go on. Switch it off with the property in its `execute`, and set what it would have written:

```sh
rustaerial inspect examples/aircraft/courier/courier.xml hold/pitch-is-on
rustaerial run examples/aircraft/courier/courier.xml --keyframe launch --seconds 20 --set hold/pitch-is-on=0 --set fcs/elevator-pos-rad=-0.02
```

```text
State after 20 s:
  body/courier/position          233.9... -126.7... 187.7... m
...
```

If the file gives a channel no `execute`, its switch is `channel/<name>/execute`, in small letters. In Python, a loop can take the place of the channel:

```python
from rustaerial import Simulation, example

flight = Simulation(example("aircraft/courier/courier.xml"), keyframe="launch")
flight["hold/pitch-is-on"] = 0
for _ in range(1200):
    error = flight["attitude/theta-rad"] - 0.1
    flight["fcs/elevator-pos-rad"] = 1.5 * error + 0.15 * flight["velocities/q-rad_sec"]
    flight.step(1)
```

In a [learning environment](learning.md#what-an-action-means), the action `properties` does the same for a policy.

Every aircraft can fly with another timestep, as with `--timestep 0.002`. Delays that the file gives in seconds last as long as before.

## Convert one

A converted aircraft is one MuJoCo file with an [aerial block](model-format.md). You can add to it what JSBSim has no words for, such as sensors, rotors or other bodies.

```sh
rustaerial convert examples/aircraft/sailplane/sailplane.xml --to plain --output sailplane.xml --keyframe launch
rustaerial run sailplane.xml --keyframe launch --seconds 60
```

```text
State after 60 s:
  body/sailplane/position          -520.5... -620.1... 444.2... m
...
```

The flight is the same to the last bit: the new file is only written if it gives exactly the same model. Its place on Earth, wind and gravity are those of the start that you name, and later keyframes do not change them. The inertia stands in `<inertial>`, and the sections of JSBSim in [`<aircraft>`](model-format.md#aircraft-with-the-elements-of-jsbsim), with their comments. What is not simulated is left out, so keep the original. The original can have a licence that also holds for what you make of it.

MuJoCo opens the form `portable`, but ignores the aircraft in it. It refuses an inertia that no real body can have, which some published aircraft do have.

## How close it is to JSBSim

Each program has its own usual settings here. Without an engine and with fixed controls, the flights of a minute from 10,000 ft differ by at most:

| Aircraft | Height | Attitude |
|---|---|---|
| Our sailplane, from 1,640 ft | 0.11 ft | 0.03° |
| c172x | 0.39 ft | 0.06° |
| c310 | 0.31 ft | 0.03° |
| SGS 1-26 | 0.49 ft | 0.05° |

These fly with their own control systems and with commands that change, and the first two under power:

| Aircraft | Time | Height | Attitude | The same on a flat Earth, with eight times as many steps |
|---|---|---|---|---|
| Our courier | 60 s | 0.02 ft | 0.13° | 0.003 ft, 0.016° |
| F450, a quadcopter | 20 s | 0.60 ft | 0.12° | 0.08 ft, 0.011° |
| c172x, glides | 60 s | 0.47 ft | 0.08° | 0.03 ft, 0.010° |
| f16, glides | 40 s | 8.1 ft | 0.09° | 0.09 ft, 0.002° |

Most of all that has two causes:

- **The Earth.** Ours is flat and stands still; JSBSim's is round and turns. At 47° north, the heading of the c172x differs by 0.16° after a minute for this reason alone. The f16 flies 6 km, and the round Earth falls away by 3 m until there, so nearly all of its 8 ft come from that. `add-planet-model` will bring a round one.
- **The step.** Both programs make 120 steps per second, but with different methods. Aircraft of JSBSim use the method `rk4` here. With Euler's, which takes about a third of the time, the c172x is 1.7 ft and 0.3° away: `--set simulation/integrator=euler`.

Without these two, at most 0.06 ft and 0.007° are left of the flights with fixed controls. What is left of the others gets smaller with the steps: eight times as many make a seventh to a tenth of the difference, for the c172x, the F450 and the courier alike. Two scripts measure all of this, [one](../conformance/references/glide_with_jsbsim.py) with fixed controls and [one](../conformance/references/power_with_jsbsim.py) with control systems and engines. [A third one](../conformance/references/controls_with_jsbsim.py) compares each component after every step: they agree within 1e-9 of their values.

## Differences on purpose

- A name that nothing defines, axes that do not fit together and unknown operations are errors. JSBSim goes on.
- A name that a control system reads and nothing defines is zero until you set it, and a warning says so. Some published aircraft expect FlightGear to set such names. Of the 59, JSBSim alone loads `dr1`, `f104`, `fokker50`, `fokker100`, `L17` and `Pterosaur`, but ends at their first step.
- A component `magnetometer` measures the World Magnetic Model of 2025, and the value `earth/year` changes the date. JSBSim has a model of 2005 and takes the date of the computer. The noise of sensors comes from our own random numbers, which repeat for the same seed.
- A reset begins completely anew. JSBSim keeps some numbers of actuators and sensors.
- Units are exact, and those of JSBSim are rounded. Values can differ by 2e-5 of their size for that.
- The wind can depend on the height, see [Air and wind](model-format.md#air-and-wind), and an aircraft has the one at its centre of mass. Wind that differs along its wing counts as turning air, see [Wind and weather](wind.md). The names of its weather work, such as `atmosphere/delta-T`, `SL-graded-delta-T`, `P-sl-psf` and `vapor-fraction-ppm`; `RH` and `dew-point-R` can only be read, and there is no `atmosphere/override`. The names of turbulence and gusts, such as `atmosphere/turb-type` and `atmosphere/cosine-gust/start`, can be set if the model asks for them with [`<turbulence>`](model-format.md#turbulence) or `<gust>` in its `<wind>`. [A note](notes/jsbsim-air.md) has what JSBSim does.
- The air has the constants of the U.S. Standard Atmosphere, 1976. JSBSim's density is higher by 9e-6 of its size.

## Speed

[The benchmarks](benchmarks.md#aircraft-beside-jsbsim) have the same aircraft in both programs. To measure yours:

```sh
rustaerial bench examples/aircraft/sailplane/sailplane.xml --keyframe launch --copies 1,64 --rounds 1
```
