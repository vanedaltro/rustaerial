# Model format

A rustaerial model is a MuJoCo XML file with one extra block, `<aerial>`. MuJoCo describes bodies, joints, shapes, motors and sensors. The aerial block adds what MuJoCo has no words for: rotors, batteries, wings, aerodynamic tables and control systems.

`add-model-format` reads and writes this format. Elements that later changes bring are marked below. An editor that knows XML schemas can check the block and explain its attributes with [`schema/aerial.xsd`](../schema/aerial.xsd).

## Two ways to write it

MuJoCo refuses a file with elements it does not know, including elements in another XML namespace. The block itself has no namespace; its attributes can, such as the one that tells an editor where the schema is. It does accept custom text and keeps it when saving. So the block can be written in two places:

| Form | Where the block is | Opens in MuJoCo |
|---|---|---|
| **Portable** (default) | In `<custom><text name="rustaerial">`, as CDATA | Yes |
| **Plain** | Directly under `<mujoco>` | No |

Both mean the same. `Document::converted` changes one into the other, `Loader::convert_file` does it with all models that a file attaches, and so does `rustaerial convert` on the command line. The plain form is easier to edit, because editors can check and colour it. A third option keeps the block in its own file, which opens in MuJoCo too: `<text name="rustaerial" data="file:quad.aerial.xml"/>`. The path is seen from the main file, or else from the file that names it. `<aerial>` is the root of that file. Alone it is not a model, because it only refers to bodies and never describes them.

Checked with MuJoCo 4.2.0: [`examples/quadrotor.xml`](../examples/quadrotor.xml) loads, and still has its aerial block after MuJoCo saves it again. With a quarter of its weight as the control value of each motor, its height changes by less than 1 mm in 5 seconds, in MuJoCo and here. Tests check both, and the [first tutorial](tutorial.md) shows it here.

A model has one block. MuJoCo reads only CDATA in a text, so the block must be in `<![CDATA[...]]>` or, with `<` as `&lt;`, in the attribute `data`. Mistakes are always shown with their line in the real file.

Writing keeps the order of everything, all attributes and all comments. Indentation, empty lines, the XML declaration and a document type are not kept. `]]>` would end the CDATA. In attributes it is written as `]]&gt;`, which means the same. In a comment inside the block it becomes `]] >`, the only change of content.

## Joining the two halves

The aerial block refers to MuJoCo elements by name. It never repeats a position or a mass.

| Aerial element | Refers to | Effect |
|---|---|---|
| `rotor` | an `actuator` | Replaces the plain thrust of that motor with a rotor model |
| `rotor` | a `site` | A rotor without a counterpart in MuJoCo |
| `wing`, `drag`, `aerodynamics` | a `body` | Forces on that body |
| `surface` | a `joint` | The joint angle is the deflection |
| `battery` | a `body` | The body that carries it |
| `barometer` and other sensors | a `site` | Where it measures, and along which axes |
| `sensor_errors` | a sensor of either half | Its readings differ from the truth |
| `tank` | a `body` | Its mass changes that body |

When a rotor replaces an actuator, the control value keeps its meaning. If the MuJoCo motor takes newtons, so does the rotor: it finds the speed that would give this thrust in still air. A policy can therefore move between the two simulators. `command="speed"` (in rad/s) or `command="throttle"` (from 0 to 1, needs an electric motor) choose another meaning.

Some things differ from the plain motor of MuJoCo:

- The thrust becomes less when air flows through the rotor, as in a climb.
- A rotor does not turn backwards. A control value below zero means zero, and a control range that goes below zero gives a warning.
- The torque on the body comes from `ct`, `cp` and `diameter`, not from the `gear` of the actuator. If the two differ by more than 5 %, there is a warning. In `examples/quadrotor.xml` they differ by 2.3 %. If the signs disagree about the direction of `spin`, that is an error.
- Rotors stand still at the start and after a reset. `Simulation::settle_rotors` gives them the speed that belongs to their control values, for a start in flight.

A rotor at a `site` has no actuator in MuJoCo. It gets a control value of its own, with the name of the rotor. These come after those of all MuJoCo actuators, and are 0 in the keyframes of the file.

A tilting rotor needs nothing special. Its site is on a body with a hinge joint, and the thrust turns with it.

If `replicate` or `attach` copies what an element refers to, the element is copied as well and gets the same addition to its name. A battery with a `body` is copied with that body, and each rotor uses the battery of its own vehicle. A battery without a `body` is shared by all copies that `replicate` makes, but each attached model has its own.

## Elements

| Element | Purpose | Change |
|---|---|---|
| `default` | Shared values, also by class, as in MuJoCo | `add-model-format` |
| `rotor`, `motor`, `battery`, `drag` | Electric propulsion and simple drag | `add-rotor-propulsion` |
| `place`, `barometer`, `airspeed`, `gps_position`, `gps_velocity`, `optical_flow`, `rotor_speed`, `battery_voltage`, `battery_current`, `battery_charge` | Sensors that MuJoCo does not have, and where on Earth they are | `add-sensors` |
| `sensor_errors` | How any sensor errs, and when it measures | `add-sensors` |
| `atmosphere`, `wind` | Air and its movement, see [Air and wind](#air-and-wind) | `add-atmosphere-and-wind` |
| `aerodynamics` with `axis`, `function`, `table` | JSBSim aerodynamics | `add-jsbsim-models` |
| `aircraft` | A whole aircraft with the elements of JSBSim | `add-jsbsim-models` |
| `flight_control`, `autopilot`, `system`, inside `aircraft` | JSBSim control systems | `add-flight-control` |
| `propulsion`, inside `aircraft` | JSBSim engines with propellers, if they are electric. Others stay without effect, with a warning | `add-flight-control`, `add-engine-library` |
| `controller` | Flies a vehicle with rotors. Neither MuJoCo nor JSBSim has it | `add-flight-control` |
| `wing`, `surface`, `airfoil`, `interaction` | Wings by strips and rotor wash | `add-vtol-aerodynamics` |
| `engine`, `tank` of our own | Fuel engines | `add-engine-library` |
| `gas_cell` | Airships and balloons | `add-lighter-than-air` |
| `task` | Learning task defaults | `add-rl-environments` |

Until its change is done, an element is an error, because the model would not fly as written.

JSBSim's elements keep their names and structure, so they can be pasted in. In a pasted JSBSim part, `<aerodynamics units="jsbsim">` keeps JSBSim's own defaults. See [Aerodynamics](#aerodynamics).

## Attributes

| Element | Needed | Optional |
|---|---|---|
| `aerial` | `version` | |
| `default` | `class`, except for the outermost | |
| `rotor` | `actuator` or `site`, `spin`, `diameter`, `ct` and `cp` or their tables | `name`, `class`, `command`, `inertia`, `battery` |
| `motor`, inside `rotor` | `kv` and `resistance`, or `time_constant` | with `kv`: `no_load_current`, `current_limit` |
| `table`, inside `rotor` | `name` (`C_THRUST` or `C_POWER`), `file` | `speed` |
| `battery` | `cells`, `capacity` | `name`, `class`, `body`, `resistance` |
| `drag` | `body`, `area` (three numbers), `cd` | `name`, `class` |
| `aerodynamics` | `body` | `name`, `units` (`si` or `jsbsim`) |
| `aircraft` | `body` | `name`, `origin` |
| `controller` | `body`, `level` | `name`, `rate`, `rate_gain`, `yaw_gain`, `attitude_gain`, `velocity_gain`, `position_gain`, `most_rate`, `most_tilt`, `most_speed` |
| `place` | `latitude`, `longitude` | `altitude`, `heading`, `year` |
| `atmosphere` | | `temperature_offset`, `graded_offset`, `sea_level_pressure`, `pressure_gradient`, `humidity` |
| `wind` | | `velocity`, or `speed` and `from`; `profile` (`uniform`, `logarithmic`, `power` or `table`), `height`, `roughness` (needed with `logarithmic`), `exponent` |
| `layer`, inside `wind` | `height`, `factor` | |
| `turbulence`, inside `wind` | `wind_speed`, except with `culp` | `model` (`dryden`, `von_karman` or `culp`), `severity`, `span`; with `culp`: `gain`, `rate`, `rhythm` |
| `gust`, inside `wind` | `velocity`, `rise` | `name`, `axes` (`world`, `compass`, `body` or `flow`), `start`, `begin` (`time` or `waits`), `hold`, `fall` |
| `barometer`, `airspeed`, `gps_position`, `gps_velocity`, `optical_flow` | `site` | `name` |
| `rotor_speed` | `rotor` | `name` |
| `battery_voltage`, `battery_current`, `battery_charge` | `battery` | `name` |
| `sensor_errors` | `sensor` | `class`, `part`, `scale`, `misalignment`, `bias`, `bias_deviation`, `noise` or `noise_density`, `instability`, `drift`, `range`, `resolution`, `rate`, `delay` |

`spin` is `cw` or `ccw`, seen from where the thrust points to. `command` is `thrust`, `speed` or `throttle`. `ct` is thrust / (density · n² · diameter⁴) and `cp` is power / (density · n³ · diameter⁵), where n is in turns per second. They are used at every advance ratio. A table gives them over the advance ratio instead.

The density of the air is the `density` of MuJoCo's `option`. If that is 0 or missing, it is 1.225 kg/m³ for rotors and `drag`. With an `<atmosphere>` it follows the altitude instead. A body with a `drag` element does not also get the simple fluid forces of MuJoCo.

Defaults work as in MuJoCo: `<default class="small">` inside the outermost `<default>` begins with the values around it, and `class="small"` uses it. Names, and references to MuJoCo elements, cannot be defaults.

### Motors and batteries

What turns a rotor is described in one of three ways:

| In the `rotor` | Speed of the rotor |
|---|---|
| No `motor` | Follows the control value at once |
| `<motor time_constant="50 ms"/>` | Follows it with this delay |
| `<motor kv="920 rpm/V" resistance="120 mOhm"/>` | Comes from the voltage, the current and the load. The rotor also needs `inertia` and `battery` |

If the classes of a rotor use both `time_constant` and `kv`, the class nearest to the rotor decides. In one `motor` element, the two are an error. So is a `current_limit` or `no_load_current` nearer to the rotor than a deciding `time_constant`, because it would have no effect.

`inertia` is that of the propeller and the turning part of the motor. The mass and inertia of the body in MuJoCo must include them, as for a rotor that stands still.

A cell of a `battery` has 4.2 V when full and 3.2 V when empty, with a straight line between them. These are usual values for lithium polymer cells, and cannot be changed in the file yet. The voltage also falls with the current, by `resistance`, which is that of the whole battery.

### Table files

The path in `file` is seen from the file with the block. Three kinds of files are read, all with the advance ratio J = speed of the air through the rotor / (n · diameter):

| Kind | Content |
|---|---|
| Rows | Two numbers in each row: J and the coefficient |
| With a heading | A heading with `J`, and with `CT`, `CP` or both, in any order. Other columns are ignored. The [propeller database of the University of Illinois](https://m-selig.ae.illinois.edu/props/propDB.html) has this form |
| APC | The [performance files of APC](https://www.apcprop.com/technical-information/performance-data/), as they are, with one table for each speed |

Spaces, tabs, commas or semicolons stand between values, and a line that begins with `#` is a comment, even if it looks like a heading. J must grow from row to row. Between rows the coefficient follows a straight line, and beyond the first and last row it keeps their value. `RotorState::steps_outside` counts the steps in which that happened.

An APC file has tables for many speeds. `speed` chooses one, and the nearest is used at all speeds of the rotor:

```xml
<table name="C_THRUST" file="PER3_10x5E.dat" speed="6000 rpm"/>
<table name="C_POWER" file="PER3_10x5E.dat" speed="6000 rpm"/>
```

It is an error if `speed` is missing in such a file, or is outside of its speeds. No data of propeller makers is part of this repository.

## Aerodynamics

`aerodynamics` puts forces from functions and tables on any body, also one that hangs on others. Inside are the elements of JSBSim's section of this name, and a `metrics` with the sizes:

```xml
<aerodynamics name="wing" body="chassis">
  <metrics>
    <wingarea unit="M2">0.3</wingarea>
    <location name="AERORP" unit="M"><x>0.02</x></location>
  </metrics>
  <axis name="LIFT">
    <function name="wing/lift">
      <product>
        <property>dynamic_pressure</property>
        <property>metrics/wing-area</property>
        <table>
          <independentVar>angle_of_attack</independentVar>
          <tableData>
            -0.2  -0.9
             0.0   0.1
             0.2   1.1
          </tableData>
        </table>
      </product>
    </function>
  </axis>
</aerodynamics>
```

- The results of an axis are in N and N·m, unless its `unit` is `LBS` or `LBS*FT`. Sizes need a `unit`. Places are along the axes of the body, seen from its origin.
- `AERORP` is where the forces act. Without it, this is the origin of the body.
- A property can have a name in SI units, such as `angle_of_attack`, or one of JSBSim, such as `aero/alpha-deg`, which is in its unit. The session lists all of them below `aircraft/<name>/`.
- With `units="jsbsim"`, all is as in a file of JSBSim: pounds and feet, only its names, and places in inches to the rear, to the right and up.
- The axes that go together are `DRAG`, `SIDE` and `LIFT`, or `AXIAL`, `SIDE` and `NORMAL`, or `X`, `Y` and `Z` with one `frame`, which is `BODY`, `STABILITY` or `WIND`. Torques are `ROLL`, `PITCH` and `YAW` with one `frame`. [This note](notes/jsbsim-functions.md) says where each points, and describes functions and tables.
- The air is the standard atmosphere at the altitude of the body, with [the wind](#air-and-wind) at its centre of mass. Wind that differs along the span of its wing turns it, see [the guide](wind.md#a-first-flight-in-the-wind). Like a body with `drag`, one with `aerodynamics` does not also get the simple fluid forces of MuJoCo.

### Aircraft with the elements of JSBSim

`aircraft` makes an aircraft of a body. `rustaerial convert` writes it, and it can also be written by hand:

```xml
<aircraft name="glider" body="hull" origin="2.2 0 0 m">
  <property value="0.02">fcs/elevator-pos-rad</property>
  <property value="1.5" fixed="true">aero/own-factor</property>
  <metrics> ... </metrics>
  <ground_reactions> ... </ground_reactions>
  <aerodynamics> ... </aerodynamics>
  <external_reactions> ... </external_reactions>
  <flight_control> ... </flight_control>
</aircraft>
```

- The four sections are those of an `fdm_config`, always in the units of JSBSim. Each can be left out. Unlike in JSBSim, none can be in another file.
- `origin` is where the origin of the body is in the axes of these sections, which point to the rear, to the right and up. With `0 0 0 m`, which it is without the attribute, places count from the origin of the body.
- The mass is that of the body, so `mass_balance` is an error.
- A `property` gives a start to a number of the aircraft, by any of its names, or defines a new one. With `fixed="true"` it never changes.
- The ground is the plane z = 0 of the world, apart from all shapes.

## Controllers

`controller` lets a vehicle with rotors fly by itself. It is an extension of ours, which MuJoCo and JSBSim do not have:

```xml
<controller name="pilot" body="drone" level="position" most_speed="2 2 1"/>
```

The body needs a free joint, and rotors that push along its z axis. Their places, the mass, the inertia and the delay of the rotors come from the model, so nothing has to be tuned. They can be tilted, see below. [`examples/waypoint_drone.xml`](../examples/waypoint_drone.xml) is a complete one.

| `level` | Commands below `controller/<name>/` |
|---|---|
| `mixer` | `thrust` in N, `torque_x`, `torque_y` and `torque_z` in N·m. Only shares them among the rotors, and measures nothing |
| `rates` | `thrust` in weights, `roll_rate`, `pitch_rate`, `yaw_rate` |
| `attitude` | `thrust` in weights, `roll` to the right, `pitch` with the nose down, `heading_rate` |
| `velocity` | `velocity_x`, `velocity_y`, `velocity_z` in world axes, `heading_rate` |
| `position` | `x`, `y`, `z`, `heading`. At first those of the body |

- Commands are values of the run, so they can change while it flies: `--set controller/pilot/z=3`.
- `controller/<name>/execute=0` switches it off. The control values then stay until somebody sets them. Whoever flies by hand switches it off too.
- It works at most once in each step, and `rate` times in a second, which is 500 if it is not given.
- The gains are in 1/s: how much of an error is corrected in a second. Those that are left out follow from the model.
- `most_rate` (5 5 2 rad/s), `most_tilt` (0.6 rad) and `most_speed` (3 3 2 m/s) are the limits of what the outer loops ask for.
- **Tilted rotors** turn the vehicle about z with their thrust too. Where that helps the torque of the air, nothing changes. Where it is stronger than the air and against it, a rotor that gains speed turns the vehicle the wrong way first. Then turns about z are slower the closer both are to each other, from a fifth of a second to some seconds, and a `yaw_gain` that is too high for it is an error. If both are almost the same, every level but `mixer` refuses the vehicle.
- Finding the delay of the rotors takes some steps of the whole model while it is loaded. With a very short timestep and very many bodies these would be too many, which is an error.

These are the controllers behind the [action levels](learning.md#what-an-action-means) of learning environments. Control systems with other parts are written with the components of JSBSim, in `flight_control` of an `aircraft`.

## Air and wind

[Wind and weather](wind.md) is the guide, with the range and the cost of each part. Without these elements the wind is that of MuJoCo's `option`, the same everywhere. Only the main file can describe the air of a model.

```xml
<wind speed="5 m/s" from="270 deg" profile="logarithmic" height="10 m" roughness="0.03 m"/>
<atmosphere/>
```

- `wind` takes its velocity from `velocity` in world axes, from `speed` and `from`, or from MuJoCo's `option`, but only from one of them. `from` is the direction on a compass from which it comes, as in a weather report; `heading` of `<place>` says where north is.
- A `profile` changes the speed with the height z above the ground, which is at z = 0. The given velocity is that at `height`, 10 m if left out. `logarithmic` is ln(z / `roughness`) / ln(`height` / `roughness`), with no wind at the height of `roughness` and below. `power` is (z / `height`)^`exponent`, 1/7 if left out. Both hold over flat land, up to about 100 m. `table` takes the wind from elements `<layer height="20 m" factor="0.8"/>` inside of `wind`, from the lowest to the highest: `factor` is the share of the given velocity at that height. It changes in a straight line between two layers and stays the same beyond them. The direction is the same at every height.
- Each rotor feels the wind at its own centre, each drag area at the centre of mass, each ellipsoid at its middle, and each airspeed sensor at its site.
- With `atmosphere`, the density for rotors, `drag` and MuJoCo's fluid forces is that of the US Standard Atmosphere 1976 at their altitude, which is `altitude` of `<place>` plus z. A commanded thrust still means the thrust in `density` of MuJoCo's `option`, so a rotor pushes less high up. MuJoCo's fluid forces need a `density` or `viscosity` above zero to be there at all, and get both from the atmosphere then.
- The attributes of `atmosphere` make [another day than the standard one](#weather), also for aircraft and barometers.
- A wind set for one copy, such as `air/added_wind` or the term `wind` of an environment, is added to the velocity at `height`, and follows the profile too.

`rustaerial run` shows the wind at a body or rotor as `body/<name>/wind` and `rotor/<name>/wind`, if it is not the same everywhere, and with an atmosphere also `air_density`.

### Weather

```xml
<atmosphere temperature_offset="20 K" graded_offset="0 K" sea_level_pressure="1005 hPa" humidity="0.6"/>
```

- `temperature_offset` makes the air warmer by as much at every altitude. `graded_offset` adds to it at sea level and fades in a line to nothing at 91 km, so it changes the gradient. Each is from -90 to 90 K. The pressure at altitude follows: it falls more slowly in warm air.
- `sea_level_pressure` is 1013.25 hPa if left out. `pressure_gradient` is how much it grows along x and y of the world, such as `1 0 hPa/km`. No wind comes from that; `<wind>` gives it.
- `humidity` is the relative humidity at the origin of the world, from 0 to 1. The share of vapour is then the same at every altitude where the air can hold it. Humid air is lighter, and sound is faster in it.

The density agrees with JSBSim within 5e-5 of its size on most days; [the guide](wind.md#how-far-to-trust-it) has the exceptions. With `<atmosphere>`, each copy has a weather of its own, and it can change during a run: `air/temperature_offset`, `air/graded_offset`, `air/sea_level_pressure` in Pa, and `air/vapor`, the mass of vapour for each mass of dry air.

### Turbulence

```xml
<wind speed="8 m/s" from="270 deg"><turbulence wind_speed="8 m/s"/></wind>
```

Turbulence is random wind that is added to the other. Each vehicle has its own, also of the same model in another copy, and the same seed gives the same turbulence again.

- `dryden` follows the spectrum of Dryden in the military specification MIL-F-8785C, and `von_karman` the other spectrum there. That one is closer to measurements at short waves. Its filters are within 7 % of it over the two decades around the length of the turbulence.
- `wind_speed` is the wind 6 m above the ground that makes the turbulence. It is not taken from `<wind>`, which can be another for each copy. Below 300 m it gives the strength: the vertical part is a tenth of it, and the others are up to twice as strong near the ground. The specification calls 8 m/s light, 15 m/s moderate and 23 m/s severe.
- `severity` gives the strength above 600 m, from 0 to 7. 3 is light, which is the default, 4 is moderate and 6 severe. Between the two heights both are mixed. 0 turns everything off.
- `span` is how wide the vehicle is. Gusts that are about as long turn the air around it, which rolls, pitches and yaws it: each rotor then feels other air. If left out, it is the span of the aircraft, or from tip to tip of the rotors. 0 is for a point.
- `culp` is another model of JSBSim: a wave up and down with `rate` from 0 to 30 Hz, mixed with spikes. `rhythm` is the share of the wave, from 0 to 1, and `gain` the strength of all, where 1 is 12 m/s. It has no spectrum of real air.

The specification is for aircraft, which fly fast through gusts that hardly change meanwhile. A drone that hovers does not move through the air. Here the gusts pass it with `wind_speed` then, or with their own strength if that is more. This is a rule of ours and not of the specification: the strength stays right, and how fast it changes is an estimate. The turning is that of the specification if the vehicle moves through the air with at least `wind_speed`. Below that it shrinks with the airspeed, and in still air there is none, because nothing says from where the gusts come. So give a `<wind>` too, such as the one above, if gusts should roll a drone that hovers. Heights below 3 m count as 3 m. Trees and houses make stronger and shorter gusts than these models have.

What each copy can change during a run: `air/turbulence/type` (0 none, 2 Culp, 3 or 4 Dryden, 5 von Kármán, as in JSBSim), `wind_speed`, `severity`, `gain`, `rate` and `rhythm` there, and `body/<name>/turbulence/span`. `body/<name>/turbulence/velocity` and `turning` show what it is now.

### Gusts

```xml
<wind><gust name="front" velocity="0 6 0 m/s" start="5 s" rise="1 s" hold="2 s" fall="1 s"/></wind>
```

A gust rises as half a wave of a cosine, stays for `hold`, and falls in the same way. It is the same everywhere. `hold` is 0 and `fall` is as long as `rise` if left out.

- `axes` says what `velocity` means: x, y and z of the world, or with `compass` north, west and up. With `body` it is forward, left and up of each vehicle, and with `flow` forward is where the vehicle moves through the air. Both are taken when the gust starts, and the gust does not turn with the vehicle afterwards.
- It starts at `start`, 0 if left out. With `begin="waits"` it does not start alone: setting `gust/<name>/running` to true starts it with the next step, as often as you like, and false stops it. Started like this it ends as in JSBSim: a step that reaches beyond its end has no gust, so one that is shorter than a step never blows.

Each copy can change the gust during a run: `start`, `rise`, `hold`, `fall`, `speed`, `direction`, `axes` and `time` are below `gust/<name>/`. A model can have 16 gusts.

### Downbursts

```xml
<wind><downburst name="storm" position="1500 0 0 m" radius="800 m" speed="20 m/s" height="60 m"/></wind>
```

A downburst is a round column of cold air that falls to the ground and spreads to all sides. Who flies through one meets headwind, then falling air, then tailwind. The wind is that of Oseguera and Bowles (NASA TM-100632, 1988), which does not change with time and loses no air:

- `speed` is the largest horizontal speed. It is reached at 1.12 times `radius` from the middle and at `height` above `position`, which is 1/20 of the radius if left out.
- The air in the middle falls with up to 17.8 · speed · height / radius, high above the ground. At the ground nothing falls.
- Its middle, size and speed can change during a run, as `downburst/storm/position` and so on.

### Wind fields

```xml
<wind><field name="gap" file="gap.csv" position="100 0 0 m" factor="1" outside="nothing"/></wind>
```

A field is wind on a regular grid, such as the result of another program for the air around a building. The file is text:

```text
# A jet along x, strongest at y = 0
y, u
-1, 0
 0, 5
 1, 0
```

- The first line names the columns in any order: the place `x`, `y`, `z` in m, the moment `t` in s, and the velocity `u`, `v`, `w` along x, y and z in m/s. At least one of each group is needed. Without a place the wind is the same all along that axis, and without `t` at all times. A velocity without a column is zero.
- Every other line is one place. The lines can have any order, but the grid must be complete, and the places along each axis evenly spaced, to 2 % of their distance. Commas, semicolons, tabs and spaces separate numbers. Empty lines and lines with `#` at the front do not count.
- Between the places the wind is linear along each axis and in time. Before the first and after the last moment it stays as it is there. Outside of the grid there is none, or with `outside="edge"` that of the nearest edge.
- `position` is where the origin of the file is in the world, and `factor` multiplies all velocities.
- A model can have 16 fields, and all together 4,194,304 places. Each takes 24 bytes in the model. Each field costs time at every rotor and every drag area in every step.

Downbursts, fields and the other wind are added up.

## Sensors

MuJoCo's sensors stand in its element `sensor`, and [most of them are read](mjcf-support.md). The block adds those that it does not have:

| Element | Numbers | What it shows |
|---|---|---|
| `barometer` | 1 | The pressure of the still air by the standard atmosphere at its altitude, in Pa |
| `airspeed` | 1 | The speed of the air against the x axis of its site, in m/s |
| `gps_position` | 3 | Where it is in the world, in m. `Place::location` turns that into latitude, longitude and altitude |
| `gps_velocity` | 3 | Its velocity along the axes of the world, in m/s |
| `optical_flow` | 2 | How fast the surface in front of it moves past, in rad/s along x and y of its site. The ray goes along z |
| `rotor_speed` | 1 | In rad/s |
| `battery_voltage`, `battery_current`, `battery_charge` | 1 | In V, A and C. The charge is what was taken from the battery |

```xml
<place latitude="47.4 deg" longitude="8.55 deg" altitude="430 m" year="2026.5"/>
<barometer name="baro" site="imu"/>
<rotor_speed name="front_left" rotor="front_left"/>
```

Their readings come behind those of all MuJoCo sensors, in the order of the block, so that those of MuJoCo stay where they are. A sensor is copied with its site, rotor or battery.

`place` says where on Earth the origin of the world is. `heading` is the direction of the x axis, clockwise from north; without it, x points to the east and y to the north. With a `year` from 2025 to 2030, such as `2026.5`, a `magnetometer` shows the field of the World Magnetic Model there, in tesla. Without a `year` it shows `magnetic` of MuJoCo's `option`, in the unit of that. Only the `place` of the main file counts.

### Errors of sensors

Without `sensor_errors` a sensor shows the truth, as in MuJoCo. One element changes one sensor of either half, with all its copies:

```xml
<default>
  <default class="imu"><sensor_errors part="bmi270" rate="400 Hz" delay="5 ms"/></default>
</default>
<sensor_errors sensor="accel" class="imu" range="-8 8 g"/>
<sensor_errors sensor="gyro" class="imu"/>
<sensor_errors sensor="baro" noise="2 Pa" bias_deviation="0.5 hPa" rate="50 Hz"/>
```

| Attribute | Meaning |
|---|---|
| `scale`, `misalignment`, `bias` | Always the same: a factor, a rotation vector, and what is added |
| `bias_deviation` | The standard deviation of what is added besides. It is chosen anew for each copy and each start |
| `noise` or `noise_density` | White noise: the standard deviation of a reading at any rate, or the coefficient *N* of IEEE Std 952, which is the Allan deviation at 1 s and gives *N* · √rate. **The density of a data sheet is √2 times as large,** see below |
| `instability` | The bias instability *B* of a gyroscope or accelerometer. The lowest point of its Allan deviation is 0.664 *B* |
| `drift` | A random walk of the bias. After *t* seconds its standard deviation is this times √*t* |
| `range` | The smallest and the largest reading |
| `resolution` | The distance between two readings |
| `rate` | How often it measures. Without it, once in each step |
| `delay` | The time from the measurement to its arrival. A long delay at a high rate [takes time](benchmarks.md#with-sensors) in every step, so a sensor that has one should have a `rate` |

One number counts for x, y and z, or there are three. Directions and attitudes have errors as angles, and neither `scale` nor `range`. `rate` and `delay` replace `interval` and `delay` of the MuJoCo sensor, which count too if `nsample` is there. A `rate` faster than the steps gives a warning.

`part` takes the errors of a common inertial sensor from its data sheet, and attributes beside it or nearer to the sensor replace single values. A `part` replaces the errors of all weaker defaults, but not their `rate` and `delay`.

| `part` | Data sheet | Tables |
|---|---|---|
| `bmi088` | Bosch Sensortec BST-BMI088-DS000-19, revision 1.9, January 2024 | 4, 5 |
| `bmi270` | Bosch Sensortec BST-BMI270-DS000-08, revision 1.6, March 2026 | 2, 3 |
| `icm42688p` | TDK InvenSense DS-000347, revision 1.6, 20 June 2021. A later revision exists that we have not read | 2, 1 |

Data sheets of small sensors state a density *S* for which the noise in a bandwidth *W* has the standard deviation *S* · √*W*. A sensor has half of its rate as bandwidth, so `noise_density` is *S* / √2: for the 160 ug/√Hz of a sheet, write `113 ug/sqrt(Hz)`. `part` does this already.

All are **typical** values, not the largest that the maker allows, for the widest range. The typical offset is taken as `bias_deviation`. The sheets give no bias instability and no drift, so these are zero: for long flights without GPS, measure them. Scale and misalignment differ for each part and are left out. The values, and how they become SI units, are in [`parts.rs`](../crates/rustaerial-format/src/aerial/parts.rs).

## Contacts

Shapes, friction, softness, pairs, exclusions, limits of joints and the settings of the solver stand where MuJoCo has them, and mean the same. So the block says nothing about them. [MuJoCo XML and URDF support](mjcf-support.md) lists what is read.

Two settings belong to a task and not to the vehicle. They are options of the engine, which every program can set for a run, and are not saved in the file:

| Value | Option in Rust | Meaning |
|---|---|---|
| `contact/mode` | `ConstraintOptions::contact` | `solve` is the normal way. With `detect`, "a touch means a crash": contacts are found and reported, but have no force and cost no solver. `off` does not look for them; `<flag contact="disable"/>` in the file does the same |
| `contact/most` | `ConstraintOptions::contact_capacity` | The most contacts of a copy at one moment, instead of a number that fits the model. The file can give it too, as `<size nconmax="50"/>`. If there are more, the deepest stay, and there is one warning |

```sh
rustaerial run examples/quadrotor.xml --set contact/mode=detect
```

After a run, the program prints what touches and what touched first. `Session::contacts` gives for each contact both bodies and shapes, the position, the normal and the force; `Session::first_touch` gives the first pair since the start.

## Units

Numbers are SI. Another unit stands behind the number, as in `diameter="10 inch"` or `area="150 150 400 cm2"`. A unit of the wrong kind is an error.

| Kind | Units |
|---|---|
| Length | `m`, `cm`, `mm`, `inch` or `in`, `ft` |
| Area | `m2`, `cm2`, `mm2`, `in2`, `ft2` |
| Moment of inertia | `kg*m2`, `kg*cm2`, `g*m2`, `g*cm2`, `g*mm2` |
| Time | `s`, `ms` |
| Speed of rotation | `rad/s`, `rpm` |
| Speed constant | `rad/s/V`, `rpm/V` |
| Resistance | `Ohm`, `mOhm` |
| Current | `A`, `mA` |
| Charge | `C`, `Ah`, `mAh` |
| Angle | `rad`, `deg`, `mrad` |
| Rate of a sensor | `Hz`, `kHz` |

Errors of sensors can also have these, according to what the sensor measures. A noise density has `/sqrt(Hz)` behind its unit and a `drift` has `/sqrt(s)`, as in `160 ug/sqrt(Hz)`:

| Sensor measures | Units |
|---|---|
| Acceleration | `m/s2`, `g`, `mg`, `ug`, where 1 g is 9.80665 m/s² |
| Rate of turn | `rad/s`, `deg/s`, `mdeg/s`, `deg/h`, `rpm` |
| Angular acceleration | `rad/s2`, `deg/s2` |
| Velocity | `m/s`, `cm/s`, `mm/s`, `km/h` |
| Magnetic field | `T`, `mT`, `uT`, `nT`, `G`, `mG` |
| Pressure | `Pa`, `hPa`, `kPa`, `mbar` |
| Force and torque | `N`, `mN`, `kN`; `N*m`, `mN*m` |
| Angular momentum, energy, voltage | `kg*m2/s`; `J`; `V`, `mV` |

So the capacity of a battery is `1.5 Ah`: without the unit it would be 1.5 C. JSBSim parts keep JSBSim's `unit` attribute.

## A VTOL in outline

`wing`, `airfoil`, `surface` and `interaction` are not read yet.

```xml
<aerial version="1">
  <rotor name="tilt_left" actuator="left_motor" spin="cw" diameter="0.4">
    <table name="C_THRUST" file="apc_16x8_ct.csv"/>
    <table name="C_POWER"  file="apc_16x8_cp.csv"/>
  </rotor>
  <airfoil name="wing_section" file="mh60.csv"/>
  <wing name="left_wing" body="fuselage" airfoil="wing_section"
        root="0.05 0.1 0" tip="0.0 0.9 0.03" chord="0.24 0.18" strips="12"/>
  <surface name="left_aileron" wing="left_wing" joint="aileron_l" span="0.6 0.95" chord="0.25"/>
  <interaction rotor="tilt_left" wing="left_wing"/>
</aerial>
```

## JSBSim files

An `fdm_config` file loads directly, with its engine, system and initial-condition files. `rustaerial convert` turns it into [this format](#aircraft-with-the-elements-of-jsbsim). JSBSim has no shapes for display or collision, so the result has contact points at the landing gear and a sketch to look at, and a mesh can be added from CAD. [The guide](jsbsim-aircraft.md) flies one.

So far the sizes, the mass with point masses and tanks, the landing gear, the aerodynamics, the external forces, all control systems, and electric motors with fixed propellers work. The rest is reported with a warning, and fuel stays in the tanks. The aircraft becomes one free body with its origin at the centre of mass. All values have the names of JSBSim in its units, such as `position/h-sl-ft`, and SI names, such as `aircraft/<name>/altitude`. [This note](notes/jsbsim-files.md) says what the files mean.

Initial conditions are in a file beside the aircraft. They take the place of a keyframe, so `--keyframe reset00` starts with `reset00.xml`. Both versions of these files are read. Without one, the aircraft is at sea level on the equator, with its centre of mass at the height of the ground.

The ground is flat and hard. Steering, brakes and retraction have the names of JSBSim: `fcs/steer-cmd-norm`, `fcs/left-brake-cmd-norm`, `fcs/right-brake-cmd-norm`, `fcs/center-brake-cmd-norm` and `gear/gear-pos-norm`. Every channel of a control system can be switched off with the property in its `execute`, or with `channel/<name>/execute` if the file has none. The notes on [mass](notes/jsbsim-mass.md), [ground and external forces](notes/jsbsim-ground.md), [starts](notes/jsbsim-start.md), [control systems](notes/jsbsim-controls.md) and [electric motors](notes/jsbsim-electric.md) have the details.

The other direction, writing JSBSim files, works only for a single body and is refused with the reason otherwise.

## Versions

`version` is required, and is 1. A newer major version is refused. A second number, as in `1.2`, counts additions: such a file is read if it uses nothing that is unknown here. Unknown elements and attributes are errors, with the nearest known name as a suggestion.

One table in [`crates/rustaerial-format/src/aerial/table.rs`](../crates/rustaerial-format/src/aerial/table.rs) defines elements, attributes and units. The reader follows it, and the schema is written from it. After a change:

```sh
cargo run -p rustaerial-format --example schema > schema/aerial.xsd
```
