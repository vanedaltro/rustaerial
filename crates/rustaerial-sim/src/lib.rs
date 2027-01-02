//! Stepping of one or many copies.
//!
//! ```
//! use std::sync::Arc;
//! use rustaerial_model::{BodyHandle, BodySpec, JointKind, JointSpec, ModelBuilder};
//! # use rustaerial_model::MassProperties;
//! use rustaerial_sim::Simulation;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let mass = MassProperties {
//! #     mass: 1.0,
//! #     principal: rustaerial_math::Vec3::splat(0.1),
//! #     ..Default::default()
//! # };
//! let mut builder = ModelBuilder::new();
//! let joints = vec![JointSpec { kind: JointKind::Free, ..Default::default() }];
//! builder.add_body(BodyHandle::WORLD, BodySpec { mass, joints, ..Default::default() });
//! let model = Arc::new(builder.build::<f64>()?);
//!
//! let mut simulation = Simulation::new(model, 100)?.with_threads(4)?.with_seed(7);
//! simulation.step(500)?;
//! assert_eq!(simulation.failures().count(), 0);
//! // After one second, it falls with 9.81 m/s.
//! let speed = simulation.states().copy(99).and_then(|copy| copy.velocities().get(2));
//! assert!((speed.unwrap_or_default() + 9.81).abs() < 1e-9);
//! # Ok(())
//! # }
//! ```
//!
//! # What a step does
//!
//! First, rotors and batteries move on by the whole step.
//!
//! The integrator of the model asks for the forces once or several times. Each
//! time, the applied forces of the state come first, then the
//! [`Stages`](rustaerial_model::Stages) in their fixed order, with the actuators
//! of the model right before contact, then springs and dampers of joints.
//!
//! # Same results, whatever the number of threads
//!
//! Copies share only what never changes: the model and the stages. Random
//! numbers depend on the seed, the copy and the step, not on who asks first. So a
//! copy goes through the same calculation on any thread, and the result is the
//! same to the last bit. This holds on one machine: others can round `sin` and
//! the like in another way.
//!
//! # Memory
//!
//! With one thread, [`Simulation::step`] allocates nothing. With several, neither
//! steps nor calls allocate anything, but each thread once allocates a few small
//! pieces: what the system needs when a thread looks for work or waits for the
//! first time. On a busy machine that can be later than the first step.
//!
//! A force stage must not allocate either.

mod backend;
mod cpu;
pub mod multirotor;
mod simulation;
mod team;

pub use backend::{Backend, Failure, SimulationError, Snapshot};
pub use cpu::{CpuBackend, with_model_stages, with_parts_of};
pub use simulation::Simulation;
pub use team::Team;
