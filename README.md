# rustaerial

A simulator in Rust for robots that fly: quadcopters, drones, VTOL aircraft and flying manipulators. Built for reinforcement learning, with the aerodynamics of a flight dynamics model and the joints and contact of a robotics engine.

**[See it fly on the website](https://vanedaltro.github.io/rustaerial/)**, with recorded flights in 3D, a tutorial and the API.

**Status: work has begun.** The program `rustaerial` checks, flies, records, draws and measures models, and a [desktop app](docs/viewer.md) shows them in 3D, with forces, plots, recordings and flying by hand. An [app for the terminal](docs/terminal.md) does much of that without a display, and shows how a training goes. Both make models that fly of [STEP, glTF, STL and OBJ files](docs/cad-import.md). The engine moves free bodies and joint trees, alone or in batches, on one or more processor cores. Rotors with electric motors and batteries fly them, with drag, gravity and MuJoCo's simple fluid forces. [The air](docs/wind.md) can have another wind at every rotor, turbulence, gusts, downbursts, wind from a file, and weather. It [finds steady flights](docs/trim.md), such as a hover or a cruise, shows where a transition is possible, and gives linear models for control design. An assistant such as Claude can check, correct, fly and draw models [through a server](docs/assistants.md) on your computer. The engine can also be used as a Rust library. There is no release yet. It reads MuJoCo XML with an aerial block, URDF, and [aircraft of JSBSim](docs/jsbsim-aircraft.md), which fly as in JSBSim with their own control systems, under power if they are electric; their fuel engines have no effect yet. A [controller](docs/model-format.md#controllers) in the model flies a drone to a place without tuning. Shapes of all kinds, meshes and terrain touch each other with the friction and softness of MuJoCo, and joints have limits and friction loss. Arms, grippers and [loads on ropes](docs/manipulation.md) work with the tendons, equalities and servos of MuJoCo. Sensors show what those of MuJoCo show, or have the noise, bias, delay and failures of real ones, and there are GPS, barometer, airspeed and optical flow. Wings that are computed from their shape, and the GPU are missing.

- [First flight](docs/tutorial.md): a tutorial from installation to hover
- [The desktop app](docs/viewer.md): watch, inspect and fly models, and draw pictures
- [The terminal app](docs/terminal.md): the same in a terminal, also over SSH, and watching a training
- [For assistants](docs/assistants.md): let an assistant check, fly and correct models, and what that may do to your files
- [From CAD to a model](docs/cad-import.md): make a model of a drawing, with the command or in the app
- [Ropes, grippers and loads](docs/manipulation.md): carry something, take it and let it go
- [Aircraft of JSBSim](docs/jsbsim-aircraft.md): fly and convert them, and how close the flight is
- [Wind and weather](docs/wind.md): what the air can do, how far to trust it, and what it costs
- [Steady flight and linear models](docs/trim.md): trims, transition corridors, and starts for flights and trainings
- [Learning to fly](docs/learning.md): train a policy in Python, and write your own task
- [Roadmap](ROADMAP.md): releases, order of work and exit criteria
- [Architecture](docs/architecture.md): how the pieces fit and the main decisions
- [Model format](docs/model-format.md): MuJoCo XML with an aerial block
- [JSBSim parity](docs/jsbsim-parity.md): every JSBSim feature, where it lands, and what improves
- [MuJoCo support](docs/mjcf-support.md): which MJCF elements are read, and when
- [Conformance](conformance/README.md): how results are compared with JSBSim and MuJoCo
- [Benchmarks](docs/benchmarks.md): how long a step takes, and how it was measured
- [GPU trial](docs/gpu-trial.md): how fast and how accurate the engine could be on a graphics card, and why that is not decided yet
- [Contributing](CONTRIBUTING.md): how to build, check and add to it
- `openspec/changes/`: requirements, design and tasks for each step

[`examples/quadrotor.xml`](examples/quadrotor.xml) shows the format. It hovers here on its rotors, and in MuJoCo on plain thrust motors, with the same control values:

```sh
cargo install --locked --path crates/rustaerial-cli
rustaerial run examples/quadrotor.xml --set "actuator/*/control=2.943" --settle-rotors
```

To see it, start the app with `cargo install --locked --path crates/rustaerial-studio` and `rustaerial-studio examples/race.xml`:

![The desktop app with a drone that hovers, and arrows for its thrust](docs/images/desktop-app.png)

Without leaving the terminal, `rustaerial tui examples/quadrotor.xml` shows it there.

In Python, the [package](crates/rustaerial-python/README.md) flies models and offers learning environments to Gymnasium and PettingZoo, with arrays shared with NumPy and PyTorch. Nine tasks come with it: hover, the same in wind and turbulence, trajectory, race, landing, the failure of a motor, a load on a rope, taking a box, and a formation of 32 drones. Stable-Baselines3 has learned them, though landing not reliably and taking a box not at all, and [the policies](docs/learning.md#the-published-policies) of all but the one in wind are published.

`rustaerial --help` lists the commands. In Rust, the crate `rustaerial` has everything in one place; its documentation begins with an example.

## Licence

[MIT](LICENSE)
