# rustaerial

A simulator in Rust for robots that fly: quadcopters, drones, VTOL aircraft and flying manipulators. Built for reinforcement learning, with the aerodynamics of a flight dynamics model and the joints and contact of a robotics engine.

**Status: work has begun.** The engine moves free bodies and joint trees, alone or in batches, with gravity and MuJoCo's simple fluid forces. It is a Rust library without a release. It reads MuJoCo XML and URDF, with actuators on joints and sites. The aerial block with rotors, motors, batteries and drag is read and checked, but not simulated yet. Contact, sensors and wings are still missing.

- [Roadmap](ROADMAP.md): releases, order of work and exit criteria
- [Architecture](docs/architecture.md): how the pieces fit and the main decisions
- [Model format](docs/model-format.md): MuJoCo XML with an aerial block
- [JSBSim parity](docs/jsbsim-parity.md): every JSBSim feature, where it lands, and what improves
- [MuJoCo support](docs/mjcf-support.md): which MJCF elements are read, and when
- [Conformance](conformance/README.md): how results are compared with JSBSim and MuJoCo
- [Benchmarks](docs/benchmarks.md): how long a step takes, and how it was measured
- [Contributing](CONTRIBUTING.md): how to build, check and add to it
- `openspec/changes/`: requirements, design and tasks for each step

[`examples/quadrotor.xml`](examples/quadrotor.xml) shows the format. With plain thrust motors it hovers here and in MuJoCo:

```sh
cargo run -p rustaerial-format --example hover
```

## Licence

[MIT](LICENSE)
