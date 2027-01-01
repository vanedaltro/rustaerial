# Roadmap

Each step is an OpenSpec change in `openspec/changes/`, holding its requirements, design and tasks. This page gives the order and the conditions for each release. There are no dates: sizes are relative (S, M, L, XL).

## Releases

| Release | Outcome | Changes |
|---|---|---|
| **0.1 Hover** | A quadcopter described in MuJoCo XML flies from Rust and the command line | `bootstrap-workspace` (S), `add-flight-core` (L), `add-model-format` (L), `add-rotor-propulsion` (M), `add-command-line` (M) |
| **0.2 Learn** | A policy trained in Python on thousands of parallel drones | `add-contact` (L), `add-sensors` (M), `add-rl-environments` (L), `prove-gpu-backend` (S) |
| **0.3 See** | Import CAD, watch flights on the desktop and in the terminal, drive it from an assistant | `add-viewer` (L), `add-cad-import` (L), `add-terminal-ui` (M), `add-mcp-server` (M) |
| **0.4 Aircraft** | JSBSim aircraft load, and electric and gliding ones fly with matching results | `add-jsbsim-models` (XL), `add-flight-control` (L), `add-atmosphere-and-wind` (M), `add-trim-and-linearization` (M) |
| **0.5 VTOL** | Hover to wing-borne flight and back, also under PX4 and ArduPilot | `add-vtol-aerodynamics` (XL), `add-autopilot-bridges` (M) |
| **0.6 GPU** | The same models on the GPU | The NVIDIA measurement of `prove-gpu-backend` and its decision, then `add-gpu-backend` (XL) if it is a go |
| **0.7 Manipulate** | Arms, grippers, slung loads and swarms | `add-aerial-manipulation` (L) |
| **0.8 Full parity** | The rest of JSBSim | `add-engine-library` (L), `add-planet-model` (M), `add-lighter-than-air` (S), `add-scripts-and-outputs` (M) |
| **1.0 Stable** | Frozen Rust and Python interfaces and format version | No new scope |

## Dependencies

```mermaid
graph TD
  boot[bootstrap-workspace] --> core[add-flight-core]
  core --> fmt[add-model-format]
  fmt --> rotor[add-rotor-propulsion]
  rotor --> cli[add-command-line]
  cli --> contact[add-contact]
  contact --> sens[add-sensors]
  sens --> rl[add-rl-environments]
  rotor --> spike[prove-gpu-backend]
  rl --> view[add-viewer]
  view --> cad[add-cad-import]
  view --> tui[add-terminal-ui]
  view --> mcp[add-mcp-server]
  fmt --> jsb[add-jsbsim-models]
  rotor --> jsb
  jsb --> fcs[add-flight-control]
  jsb --> atm[add-atmosphere-and-wind]
  fcs --> trim[add-trim-and-linearization]
  atm --> vtol[add-vtol-aerodynamics]
  trim --> vtol
  cad --> vtol
  vtol --> sitl[add-autopilot-bridges]
  spike --> gpu[add-gpu-backend]
  vtol --> gpu
  rl --> manip[add-aerial-manipulation]
  fcs --> eng[add-engine-library]
  atm --> planet[add-planet-model]
  atm --> lta[add-lighter-than-air]
  trim --> eng
  eng --> io[add-scripts-and-outputs]
  planet --> io
  lta --> io
```

Two orders are deliberate. The GPU trial comes early, because it can change how the core stores its data. The GPU backend comes late, because porting physics that still changes means porting it twice. The trial on an NVIDIA card was moved from 0.2 to the start of 0.6: nothing before the backend waits for it.

After 0.2, the *See*, *Aircraft* and *Manipulate* releases can proceed in parallel with enough people. The quadcopter part of `add-autopilot-bridges` needs only 0.2 and can be moved forward. Alone, follow the release order.

## Exit criteria

A release ships when all its scenarios have passing tests, `openspec validate --all --strict` passes, its changes are archived, and the following hold.

| Release | Must be demonstrated |
|---|---|
| 0.1 | `examples/quadrotor.xml` hovers in rustaerial and MuJoCo; rigid-body motion agrees with MuJoCo within 1e-6 over 10 s |
| 0.2 | A hover policy and a racing-gate policy train from Python; the GPU trial has a written report |
| 0.3 | A quadcopter goes from a STEP file to a flying, visible model without editing XML by hand |
| 0.4 | JSBSim's F450 flies, and its c172x and f16 glide, within the published tolerances of JSBSim. Fuel engines follow in 0.8 |
| 0.5 | A quadplane and a tilt-rotor complete both transitions, and one flies a PX4 or ArduPilot mission |
| 0.6 | The GPU trial has a written go or no-go, with an NVIDIA card measured; after a go, GPU and CPU agree within the published tolerances; speed is published with hardware and settings |
| 0.7 | A drone with an arm picks up an object and places it |
| 0.8 | Every row of the parity table is done or has a written reason |
| 1.0 | Two consecutive minor releases without a breaking change |

## Speed targets

These are targets, not results. The baseline was measured on an Apple M2 with JSBSim 1.3.3, one thread, calling `run()` from Python for 3 seconds per model.

| Model | JSBSim steps per second |
|---|---|
| `ball` | 326,000 |
| `F450` (quadcopter) | 136,000 |
| `c172x` | 80,000 |
| `f16` | 78,000 |

| Target | Value | So far |
|---|---|---|
| The JSBSim F450 model, one core | 5 times JSBSim | That model loads, but its motors and controller have no effect before `add-flight-control`. [Gliding aircraft of JSBSim](docs/benchmarks.md#aircraft-beside-jsbsim) are 0.8 to 0.9 times as fast as there with Runge-Kutta 4, which they use by default, and 2.6 to 3 times with Euler. Our own quadcopter, without controller and sensors, is 11 times as fast with Euler and 4.6 times with Runge-Kutta 4 |
| A quadcopter with rotors and sensors but no contact, all cores of the same machine | 5 million environment steps per second | Without sensors: 9.0 million steps of 2 ms with Euler, 3.9 million with Runge-Kutta 4. An accelerometer and a gyroscope with noise in every step make it 2.5 times slower, which misses the target. As learning environments in Python, with observations, rewards and resets, in 32 bit and with Euler: 7.6 million steps of 2 ms without sensors, 4.3 million with them. That is 1.5 and 0.86 million actions of five steps |
| GPU, with 16,384 copies on a desktop NVIDIA card | 10 times all CPU cores of the same machine, or there is no GPU backend | Not measured yet, so the decision is open. It is planned for the start of 0.6. On an Apple M2 a trial reached 24 times for the quadcopter and 12 times for a tree of ten bodies, see the [report](docs/gpu-trial.md) |

[docs/benchmarks.md](docs/benchmarks.md#quadcopter-with-rotors) has the measurements behind the last column. On another day the same machine ran the F450 with 157,000 to 208,000 steps per second, and the comparison uses the fastest of these.

## Largest risks

1. **Scope.** JSBSim and MuJoCo are each many years of work. Each release is useful alone, so the project can stop or change direction at any of them.
2. **GPU speed.** WebGPU runs on every common card, but it is limited to 32-bit floats in practice, and passing data to PyTorch may cost more than the physics. An [early trial](docs/gpu-trial.md) on an Apple M2 found that passing every action through the CPU leaves about 2 of 24 times, and that a policy in the shader avoids it. NVIDIA is measured at the start of 0.6. The CPU backend must be good enough to train on by itself.
3. **VTOL accuracy.** The transition is hard to model, and public flight data for it is scarce. Models state what they were checked against.
4. **Contact.** Matching MuJoCo's solver is demanding. Landing and perching come first, dexterous grasping last.
5. **Compatibility claims.** No feature is called compatible without a test that compares it with the original program.

## Backlog without a change yet

Gradients through the simulation, blade and wing flexibility, acoustics, photorealistic images, soft bodies, icing, battery ageing, a ROS 2 bridge, FMI, a browser viewer, a model library, fitting parameters to flight logs, physics by [rustscape](https://github.com/vanedaltro/rustscape) for detailed power electronics.

## Starting work

Run `/openspec-apply-change bootstrap-workspace`. Archive each change once merged; that moves its requirements into `openspec/specs/`.
