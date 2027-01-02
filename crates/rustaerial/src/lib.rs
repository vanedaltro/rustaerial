//! A simulator for robots that fly. This crate has everything that a Rust program
//! needs to load, build and simulate a model.
//!
//! # Load a model and fly it
//!
//! ```
//! use std::sync::Arc;
//!
//! use rustaerial::{Simulation, State, load_file};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
//! // `path` is that of `examples/quadrotor.xml`.
//! let loaded = load_file(path)?;
//! // What the file has and the simulator does not simulate yet.
//! println!("{}", loaded.warnings);
//!
//! let model = Arc::new(loaded.model);
//! let mut state = State::new(&model);
//! // The control value of each rotor is its thrust in newtons. Four of them carry
//! // the drone of 1.2 kg.
//! state.controls.fill(1.2 * 9.81 / 4.0);
//!
//! let mut simulation = Simulation::new(model, 1)?;
//! simulation.states_mut().store(0, &state)?;
//! // Begin with turning rotors. Otherwise the drone sinks until they turn.
//! simulation.settle_rotors()?;
//!
//! // Two seconds, in steps of 2 ms.
//! simulation.step(1000)?;
//! simulation.states().load(0, &mut state)?;
//! assert!((state.time - 2.0).abs() < 1e-9);
//! // It still is one metre above the ground.
//! assert!((state.positions[2] - 1.0).abs() < 1e-3);
//! # Ok(())
//! # }
//! ```
//!
//! # Build a model in code
//!
//! ```
//! use std::sync::Arc;
//!
//! use rustaerial::Simulation;
//! use rustaerial::math::Vec3;
//! use rustaerial::model::{
//!     BodyHandle, BodySpec, JointKind, JointSpec, MassProperties, ModelBuilder,
//! };
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut builder = ModelBuilder::new();
//! builder.add_body(
//!     BodyHandle::WORLD,
//!     BodySpec {
//!         name: "ball".into(),
//!         mass: MassProperties {
//!             mass: 0.5,
//!             principal: Vec3::splat(1e-3),
//!             ..Default::default()
//!         },
//!         joints: vec![JointSpec { kind: JointKind::Free, ..Default::default() }],
//!         ..Default::default()
//!     },
//! );
//! // A thousand copies on four threads.
//! let model = Arc::new(builder.build::<f64>()?);
//! let mut simulation = Simulation::new(model, 1000)?.with_threads(4)?;
//! simulation.step(500)?;
//! assert_eq!(simulation.failures().count(), 0);
//! # Ok(())
//! # }
//! ```
//!
//! # Where things are
//!
//! | Module | Content |
//! |---|---|
//! | [`format`](mod@format) | Reading, checking and writing model files |
//! | [`model`] | Descriptions, compiled models, states, the interface for own forces |
//! | [`sim`] | Stepping one or many copies |
//! | [`mod@env`] | Learning environments: tasks, observations, rewards, resets |
//! | [`analysis`] | Steady states, linear models, sweeps |
//! | [`dynamics`] | The parts of a step: motion, accelerations, integrators |
//! | [`flight`] | Air, drag, propellers |
//! | [`math`] | Vectors, attitudes, frames, random numbers |
//!
//! What almost every program needs is also at the top.
//!
//! Units are SI; x points forward, y left and z up; quaternions have the scalar
//! first. [`model`] says more about this.

pub use rustaerial_analysis as analysis;
pub use rustaerial_dynamics as dynamics;
pub use rustaerial_env as env;
pub use rustaerial_flight as flight;
pub use rustaerial_format as format;
pub use rustaerial_math as math;
pub use rustaerial_model as model;
pub use rustaerial_sim as sim;

pub use rustaerial_format::{Loaded, Loader, load_file};
pub use rustaerial_model::{Model, ModelBuilder, State};
pub use rustaerial_sim::Simulation;
