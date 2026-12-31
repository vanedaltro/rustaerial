# From CAD to a model

`rustaerial` makes a model that flies of a STEP, glTF, STL or OBJ file. It measures the parts, finds rotors, and writes a MuJoCo XML file that you can read and change. Nothing else has to be installed.

There are two ways, with the same results: the command `rustaerial import`, and the [desktop app](#in-the-app), which shows everything in 3D. Both write down what you decided, so you can repeat the import when the drawing changes.

## With the command

Look first at what the file has. This writes nothing:

```sh
rustaerial import examples/cad/quadcopter.step
```

```text
...
examples/cad/quadcopter.step has 11 parts:
  quadcopter
  frame                  196.6 x 196.6 x 4 mm  62.12 g
  battery                75 x 36 x 30 mm       97.2 g
...
Found, but nobody agreed yet, so it has no effect:
...
  rotor front_left            likely  'propeller front left': its name says that it is a propeller, ...
...
```

**Is the size right?** STL and OBJ files do not say their unit, so you have to: `--unit mm`. If a part is missing or has "no volume", [read on below](#when-something-is-wrong).

Now weigh the vehicle, look up the data of the motor and the battery, and agree with what was found:

```sh
rustaerial import examples/cad/quadcopter.step --accept --weighed 0.45 --battery 4,1.5,0.012 --motor 2400,0.08,0.8 --output drone
```

```text
...
The vehicle 'quadcopter':
  mass            0.45 kg
...
  balance         0 mm before the middle of the rotors, 0 mm to the left
  rotors          front_left, rear_left, rear_right, front_right
...
Wrote drone/quadcopter.xml with 8 mesh files
Its settings are in drone/quadcopter.import.toml. Change them to import it again

To let it hover 1 m above the floor:
  rustaerial run drone/quadcopter.xml --set "body/quadcopter/position=0 0 1" --set "actuator/*/control=1.10362" --settle-rotors
```

The last lines are the command to let it hover:

```sh
rustaerial run drone/quadcopter.xml --set "body/quadcopter/position=0 0 1" --set "actuator/*/control=1.10362" --settle-rotors
```

```text
State after 5 s:
  body/quadcopter/position          0 0 0.999...      m
...
```

![The model of the example: a drone with a black frame, red motors and yellow propellers above a floor](images/imported.png)

`rustaerial import --help` has all options, and `--json` prints the same for programs. Files that are there stay as they are, unless you say `--overwrite`.

## In the app

Drop the file on the window of `rustaerial-studio`, or open it with the button. The app goes through five steps, in any order:

![The app with the example: its parts on the left, circles and arrows at the rotors in the 3D view, and the fields of one rotor with a tilted axis on the right](images/import.png)

1. **Size**: is the vehicle as large as in reality, and are up and front right? The red arrow points to the front, the green one to the left, the blue one up.
2. **Parts**: what each part is and weighs. Click a part in the view or in the list.
3. **Rotors**: also joints and sensors. Orange is only a guess, green is in the model, blue is chosen. Change its place, axis or direction of turning, and the view follows. To add one, click a part, then *Rotor*, *Joint* or *Sensor*.
4. **Drive**: battery and motor.
5. **Model**: mass, balance and warnings. *Write and open the model* asks before it replaces files, and then you can [fly it](viewer.md#fly).

Nothing blocks the window, and *Stop* ends what takes long. A model that was open before comes back when you close the import.

## The settings file

Beside the model is a file that ends with `.import.toml`. It has everything that was decided, and everything that was guessed with the reason. Edit it and import it instead of the drawing, on the command line or in the app:

```sh
rustaerial import drone/quadcopter.import.toml --output drone --overwrite
```

The same settings give the same model, to the last byte. A short one is enough, too. Save this as `mine.import.toml`:

```toml mine.import.toml
file = "examples/cad/quadcopter.step"
name = "mine"

[mass]
weighed = 0.45

[[part]]
path = "battery"
mass = 0.19

[[part]]
path = "frame"
density = 1600 # carbon fibre

[[rotor]]
name = "front_left"
part = "propeller front left"
position = [0.08, 0.08, 0.025]
axis = [0, 0, 1]
spin = "cw"
diameter = 0.127
```

```sh
rustaerial import mine.import.toml
```

```text
...
The vehicle 'mine':
  mass            0.45 kg
...
  rotors          front_left
...
```

Lengths are in m, masses in kg, and places and directions are those of the CAD file, not of the model. [`examples/cad/quadcopter.import.toml`](../examples/cad/quadcopter.import.toml) is complete.

| Part of the file | What it has |
|---|---|
| `file`, `name` | The CAD file, seen from the settings, and the name of the model |
| `[unit]` | `length`: `mm`, `cm`, `m`, `inch` or `ft`, instead of what the file says |
| `[axes]` | `up`, `front`: `+x` to `-z`. `origin`: the point that becomes the origin |
| `[mass]` | `weighed`: the whole vehicle. `density`: of parts without their own, usually 1200 |
| `[[part]]` | `path`, and any of `role` (`body`, `propeller`, `motor`, `battery`, `ignore`), `mass`, `density`, `wall`, `hull` |
| `[[rotor]]` | `name`, `part`, `position`, `axis` of the thrust, `spin` as seen from where the thrust points to, `diameter`, and if known `ct`, `cp`, `max_thrust`, `inertia` |
| `[[joint]]` | `name`, `kind` (`hinge`, `slide`), `parts` that move, `position`, `axis`, `range` |
| `[[sensor]]` | `name`, `kind` (`imu`, `magnetometer`, `barometer`, `gps`, `rangefinder`, `camera`), `part`, `position`, `axis` |
| `[battery]`, `[motor]` | As in the [model format](model-format.md) |
| `[drag]` | Measured drag areas, instead of the estimate |
| `[collision]` | `pieces` and `error`: how closely the shapes for contact follow the parts |
| `[limits]` | How large a file may be |

With `confirmed = false`, an entry is only a guess and has no effect.

A `[[part]]` also counts for all parts in it, until one of them says something else. A `mass` is divided among them by their volume. A part in an ignored one is ignored too, unless it has a role of its own, such as `body`.

## What is measured, and what is guessed

| | Where it comes from |
|---|---|
| Mass and inertia | STEP: from the exact surfaces. Others: from the triangles. With a weighed mass, all parts without a mass of their own are scaled to fit. **Weigh the vehicle.** Drawings rarely have wires, screws and the inside of motors |
| Rotors | Names, twisted blades, round parts, motors, or four holes for screws. Blades that are drawn one by one are one propeller if they are called so and are around the same middle. Flat blades do not show which way they turn. Check it |
| `ct`, `cp` | Those of usual propellers, 0.11 and 0.045. Take those of yours from the data of its maker |
| Inertia of a rotor | That of its own propeller alone, with all blades. The bell of the motor belongs to it too |
| Drag | The shadow of the shape along each axis, with cd = 1.1. A comment in the model says that it is an estimate |
| Contact | At most 16 convex shapes for each part, and 2048 for the whole. The import says how far they are off if it is more than 2 mm |
| Joints | From pins in holes, in STEP files only. Nothing drives them: add an actuator to the model |

A part that is drawn inside of another counts with its full mass, and so does what both have in common. A copy at the same place is noted.

## What can be read

| File | What to know |
|---|---|
| STEP (`.step`, `.stp`) | The best choice: names, parts, colours, exact masses. AP203, AP214 and AP242. Not compressed (`.stpz`) |
| glTF (`.glb`, `.gltf`) | Names, parts and colours. In m, and y is up; the import turns it. Without animations, morphs and skins. Compressed (Draco, meshopt), quantized and sparse data is refused with a message |
| STL | One part, no unit, no colour |
| OBJ | A part for each object, no unit. Colours from the `.mtl` file beside it |

Files of CAD programs themselves, such as `.sldprt` or `.f3d`, are not read. Export STEP.

Files that a glTF or OBJ file names must be in its folder or below it.

## When something is wrong

| What you see | What to do |
|---|---|
| "does not say its unit of length" | Give it: `--unit mm`, or choose it in the app |
| "has no known volume, because its surface is not closed" | Repair it in the CAD program. Or set `hull = true` for its convex hull, `wall = 0.001` for the thickness of its walls, or a `mass` for the part around it |
| "cannot be shown: face ..." | The STEP reader does not know this surface. The rest of the file is used. [What it cannot read](../openspec/changes/add-cad-import/rustscape-step.md) has the known cases. Export this part as STL to have it |
| "is unusual; if that is wrong, set the 'unit'", or "is too small and light for a model" | The vehicle would be tiny or huge. The unit is probably wrong |
| "goes through itself" | Some of the volume counts twice, or not at all. Repair it in the CAD program, or give the part a `mass` |
| "the shapes for contact ... are up to 3 mm off" | Mostly a hole that is filled, which does not matter unless something has to fit in it. More `pieces` or a smaller `error` in `[collision]` can help |
| The balance is not in the middle | The battery is not where it is in reality, or a part has a wrong mass |
| "needs more computation than is allowed" | Mostly screws with threads. Give them the role `ignore`, or raise `work` in `[limits]` |

Large drawings take a while: one with 75 MB took 8 s, and a car with 200 detailed parts 53 s, on an Apple M2 that had other work.
