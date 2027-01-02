# The desktop app

It shows a model while it is simulated, and recordings of earlier runs, and [makes models of CAD files](cad-import.md#in-the-app). You can look at everything that moves, change values, plot them, and fly by hand.

![The app with a drone that hovers: its parts on the left, the 3D view with arrows for thrust, torque and wind above a plot, and all values on the right](images/desktop-app.png)

## Start

From the folder of this repository:

```sh
cargo install --locked --path crates/rustaerial-studio
rustaerial-studio examples/race.xml
```

Without a display, for example over SSH, use [the terminal app](terminal.md).

There is no release to download yet, and the first build takes some minutes. On Linux it needs [a few packages](../CONTRIBUTING.md#getting-started).

Without a file, the window asks for one. You can also drop files on it. A STEP, glTF, STL or OBJ file begins an [import](cad-import.md#in-the-app). A model opens paused: press Space, or the button *Run*. F1 shows all keys. Everything can be reached with Tab.

**Only macOS has been tried by hand so far.** On Linux and Windows, CI builds the app and runs its tests.

## Look around

| To do this | Mouse | Keys |
|---|---|---|
| Turn the camera | Drag | Arrows |
| Move it | Drag with the right button, or with Shift | Shift and arrows |
| Nearer, farther | Wheel, or pinch | `=` and `-` |
| Choose a body | Click it, in the view or in the tree | Arrows in the tree |
| Follow it | Double click | `F` |
| See everything | | `0` |

## Run, and go back

*Run*, *Step* and *Reset* do what they say, and the menu beside them has the speed. If the machine is too slow for it, the view says so.

The bar below the view goes from the start to now. Drag it, and the view, all plots and all numbers show that moment, while the run goes on. *Now* brings you back. The app remembers a full state every 10 ms, in at most 256 MiB. When that is full it keeps every second one, so that the whole run stays there, only coarser. The present is always exact.

*Record* writes the run into a Parquet or CSV file, with 100 rows per second. It has the usual values and those that are plotted. Watching changes nothing: the file is the same as from `rustaerial run`, to the last byte.

## Watch a recording

A recording has only numbers, so it needs the model that it was made with:

```sh
rustaerial run examples/quadrotor.xml --set "actuator/*/control=2.95" --settle-rotors --record flight.parquet
rustaerial-studio examples/quadrotor.xml flight.parquet
```

Or open the model first, and then the recording. If you edited the model file in between, the app opens it again together with the recording, and says so.

In the same way, `rustaerial-studio` or a drop takes a model together with a [start](trim.md#begin-a-flight-there) that `rustaerial trim --output` has written.

## Values and plots

The list on the right has everything with a name. Search by words of the path or of the description: `front speed` finds the speeds of the front rotors. A click on a value changes it, even while it runs. That is also how the control system of an [aircraft](jsbsim-aircraft.md#an-aircraft-that-flies-itself) or a [controller](model-format.md#controllers) gets its commands: search for `hold/roll-rad` or `controller/pilot/x`. The `+` plots it. Values with the same unit share a plot. The pointer over a plot shows the numbers there, and a click goes to that moment.

## See forces

The menu *Show* puts these on top of the 3D view. The keys `1` to `8` do the same.

| Key | What | How it looks |
|---|---|---|
| `1` | Forces | Red: the thrust of each rotor. Orange: all else on a body, such as drag. Weight is left out, because it is always the same |
| `2` | Torques | Violet, along the axis about which they turn a body, by the right-hand rule. Those of rotors are beside them |
| `3` | Rotor speeds | An arc: how far the rotor turns in the time that the view names, and which way |
| `4` | Wind | A blue arrow towards each vehicle, with the wind there. Where the [wind](wind.md) can differ from place to place, also one before each rotor |
| `5` | Contacts | Green: points where shapes touch, and the force there |
| `6` | Centres of mass | A yellow point for each vehicle |
| `7` | Frames | The axes of the world and of all bodies: x red, y green, z blue |
| `8` | Trails | Where each vehicle was in the last 10 s |

Lengths are true: twice the force is twice the arrow. The line below the view says what a length means, such as "1 N = 10 cm". A recording has no forces, so it only shows the last three.

## Fly

Press `T`, or the button *Fly*, and then run. Keys and a gamepad work together. A gamepad can be plugged in at any time.

| | Keys | Gamepad |
|---|---|---|
| Climb, sink | `W`, `S` | Left stick up, down |
| Turn | `A`, `D` | Left stick sideways |
| Forward, back, left, right | Arrows | Right stick |
| Next level | `G` | Upper button: Y or triangle |
| Run or pause | Space | Start |
| Reset | Backspace | Select |

There are three levels:

1. **Speed**: the sticks give speeds. Let go, and it stops. Begin with this.
2. **Tilt**: the sticks give tilt and thrust. Let go, and it is level but drifts.
3. **Turn rates**: the sticks give turn rates and thrust. Let go, and it stays tilted, as in a race.

The controllers are those of the [learning environments](learning.md), so what you fly is what a policy flies.

## Pictures without a window

`rustaerial render` uses the same renderer, on a server without a display too:

```sh
rustaerial render examples/race.xml --output race.png --size 640x360
```

![A drone above a floor, with its shadow and parts of two gates](images/race.png)

`--show wind,forces` draws the arrows of the app on top, and prints how long they are. It needs a graphics card, or a driver that draws with the processor: Windows has one, and on Linux the package is `mesa-vulkan-drivers`. In Rust, the crate `rustaerial-render` also gives distances and the numbers of bodies and shapes, for many cameras and copies at once.

[MuJoCo support](mjcf-support.md#what-is-drawn) says what of a file is drawn and what is not. The app warns about the latter when it opens a model.

## When something is wrong

| What you see | What it means |
|---|---|
| "there is no display" | On Linux, the app was started without a desktop, for example through SSH. `rustaerial render` works there |
| "the window cannot be opened" | Nothing on this machine can draw. The message says what was missing |
| "There is no new picture" in the window | The graphics card was lost or has no memory left. The simulation goes on, and the app looks for the card again each second |
| "Slower than wanted" | The simulation needs more time than it has. Choose a lower speed, or a larger `timestep` |
