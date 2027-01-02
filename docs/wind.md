# Wind and weather

What the air of a model can do, how far each part of it can be trusted, and what it costs. [The format](model-format.md#air-and-wind) has every attribute.

## A first flight in the wind

Put this into the `<aerial>` block of a model, such as `examples/quadrotor.xml`:

```xml
<atmosphere/>
<wind speed="5 m/s" from="270 deg" profile="logarithmic" height="10 m" roughness="0.03 m">
  <turbulence wind_speed="5 m/s"/>
  <gust name="front" velocity="0 6 0 m/s" rise="0.5 s" hold="1 s" begin="waits"/>
</wind>
```

A wind that is the same everywhere needs none of this: set `air/wind`.

All parts are added up. Each rotor, drag area, ellipsoid and airspeed sensor feels the air at its own place. So a drone with its left rotors in a jet rolls. An aircraft with the tables of JSBSim has one place for the forces of the air, and its tables know no other. It feels the wind at its centre of mass, and wind that differs along its wing turns it: the rotation that fits the wind at four places between the wing tips best is taken from its roll and yaw rates, and the tables say what those do. A jet that is narrower than a quarter of the wing can be missed. Wind that differs between wing and tail is not felt.

## Change the wind during a flight

Every number of the air has a name, and each copy can have its own.

| Name | What it is |
|---|---|
| `air/wind`, `air/added_wind` | The steady wind, and what one copy has in addition, at the `height` of the profile |
| `air/temperature_offset`, `graded_offset`, `sea_level_pressure`, `vapor` | The weather, with `<atmosphere>` |
| `air/turbulence/wind_speed`, `severity`, `type` and others | The turbulence, with `<turbulence>` |
| `gust/<name>/running` | `true` starts a gust. `speed`, `direction`, `rise` and others are there too |
| `downburst/<name>/position` and others | The same for all copies. The numbers of a `<field>` cannot change |

`rustaerial inspect model.xml wind` lists those of a model.

A gust that is started with `running` blows in the steps that end before it does, as in JSBSim. One that starts at a time blows to its end.

- **Command line:** `--at` changes a value so many seconds after the beginning, as often as it is given. What cannot work is refused before the first step.

  ```sh
  rustaerial run examples/quadrotor.xml --set "actuator/*/control=2.943" --settle-rotors \
    --at "2 air/wind=5 0 0" --at "3 air/wind=0 0 0"
  ```

- **Python:** change a value between two runs. This is the same flight to the last bit.

  ```python
  import rustaerial

  hover = {"actuator/*/control": 2.943}
  simulation = rustaerial.Simulation(
      rustaerial.example("quadrotor.xml"), hover, settle_rotors=True
  )
  simulation.run(2.0)
  simulation["air/wind"] = [5, 0, 0]
  simulation.run(3.0)
  ```

- **Rust:** `Session::run_scheduled` takes the changes with their times, and `Session::change` makes one now.
- **Assistants:** the tool `set_values`, between two calls of `run`.
- **Terminal app:** the key `w`. **Desktop app:** the values on the right.

To see the wind, press `4` in [the desktop app](viewer.md), or draw a picture with `rustaerial render model.xml --output wind.png --show wind`. There is an arrow at each vehicle, and one at each rotor where the wind can differ.

In training, the terms `wind`, `turbulence`, `gust` and `weather` give every episode other air. [Learning to fly](learning.md#wind-in-training) shows how.

## How far to trust it

| Part | Good for | Not for |
|---|---|---|
| Uniform wind | Everything that is small against the changes of the wind | |
| `logarithmic`, `power` | Flat, open land, up to about 100 m | Between houses and trees, and above. Use a `table` or a `field` |
| `atmosphere` | -5 to 86 km. Above and below it stays as it is at the edge, which is much too dense above | Planets other than the Earth |
| Weather | -4 to 80 km, and differences of up to 90 K. The density is within 5e-5 of that of JSBSim on days that are up to 60 K too cold, and within 7e-5 on colder ones. Air nearly full of vapour can differ by 5e-4 when the pressure at sea level is low, because JSBSim then [keeps less of it](notes/jsbsim-air.md#weather) | The pressure of vapour over the height. At 1,000 m it is wrong by up to 0.3 % in the most humid air |
| `dryden`, `von_karman` | Aircraft that fly much faster than the gusts change, above 3 m. The specification was made for piloted aircraft | Gusts of houses and trees, which are shorter and stronger. What hovers gets the right strength, but how fast it changes is an estimate of ours. Slower than `wind_speed` through the air, a vehicle is turned less than by the specification, and not at all in still air: give a `<wind>` too if gusts should roll a drone that hovers |
| `culp` | The same flight as in JSBSim | Measured wind: nothing says that its spikes are like real ones |
| `gust` | Tests of a controller: one push whose size you know | It is the same everywhere, so it cannot roll a drone by itself |
| `downburst` | Crossing one at low height, as a pilot meets it: headwind, falling air, tailwind | How it begins and ends; it does not change with time |
| `field` | The result of another program, or measurements | Air that the vehicle itself moves. Nothing flows around buildings by itself |

The wind does not know the vehicle: there is no ground effect and no air that one drone blows onto another yet. Turbulence of two vehicles that fly side by side has nothing in common.

## What it costs

`examples/quadrotor.xml` in the air, one copy, one thread, 64 bit, Runge-Kutta 4. An Apple M2, 1 January 2027. **Other programs kept the machine very busy**, so the times are the best of 24 rounds, and the instructions say more.

| Air | Time for a step | More | Instructions for a step |
|---|---|---|---|
| None of it | 1,672 ns | | 25,800 |
| Uniform wind | 1,676 ns | +0 % | 25,800 |
| Profile: table | 2,134 ns | +28 % | 31,200 |
| Profile: logarithmic | 2,249 ns | +35 % | 31,400 |
| Profile: power | 2,477 ns | +48 % | 33,300 |
| `<atmosphere/>` | 2,844 ns | +70 % | 37,200 |
| Another day than the standard one | 3,416 ns | +104 % | 40,700 |
| Turbulence: Culp | 2,529 ns | +51 % | 34,200 |
| Turbulence: Dryden | 2,726 ns | +63 % | 37,000 |
| Turbulence: von Kármán | 2,818 ns | +69 % | 37,600 |
| A gust | 2,624 ns | +57 % | 34,900 |
| A downburst | 2,646 ns | +58 % | 35,100 |
| A field in space | 2,677 ns | +60 % | 42,600 |
| A field in space and time | 2,891 ns | +73 % | 46,400 |

This drone is a single body, so the air is much of its step. Most of the cost is to ask for each rotor apart, about 400 ns here, and comes only once when several parts are used together. Euler's method asks a quarter as often.

To measure your own: `rustaerial bench model.xml --copies 1 --threads 1`.
