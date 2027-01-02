//! Bodies, joints and integration of rustaerial.
//!
//! Moves one copy of a model. The crate knows only the
//! [`Stages`](rustaerial_model::Stages), not what forces they are. The actuators
//! of the model act after the stages of the kind
//! [`Control`](rustaerial_model::StageKind::Control).
//!
//! - [`step()`] moves a state on by one timestep, with the integrator of the
//!   model.
//! - [`forward()`] computes the accelerations of a state.
//! - [`Workspace::contacts`] then tells where shapes touch, and with what force.
//! - [`motion`] computes only where the bodies are and how they move.
//! - [`measure`] computes what the sensors of the model would show without errors. A
//!   step also applies the errors, and writes the readings into the state.
//! - [`attach()`] holds bodies together where they are.
//! - [`step_accelerations`] computes those that a step with implicit damping
//!   uses.
//! - [`settle_rotors`] gives the rotors the speeds that fit their commands.
//! - [`hold()`] lets what aircraft remember go on while nothing moves, to find steady states.
//! - A [`Mobility`] tells how much inertia a joint or actuator feels.
//! - A [`Workspace`] holds the memory for all of them. Each thread has its own.
//!
//! The method is the articulated-body algorithm of Roy Featherstone, *Rigid Body
//! Dynamics Algorithms*, Springer 2008 ("RBDA"), chapter 7. Its cost grows
//! linearly with the number of bodies. A model with a single free body takes a
//! shorter path.
//!
//! # Changing mass
//!
//! The mass, centre and inertia in [`State::masses`](rustaerial_model::State)
//! can change between steps, without any call to this crate. This means:
//!
//! - Velocities belong to the joints and the body origin, not to the centre of
//!   mass. Changing the mass changes no velocity.
//! - When a payload is released, it leaves with the velocity that it had as a
//!   part of the body. What remains and what left then have the momentum of the
//!   whole before, so no force acts. The centre of mass of what remains is
//!   another point of the body. If the body turns, that point has another
//!   velocity, although nothing was accelerated.
//! - Mass that is thrown out, such as the exhaust of a rocket, takes extra
//!   momentum with it. A force stage has to add that as thrust.
//! - During a step the mass is constant. The forces from mass that shifts inside
//!   the body, such as fuel, are not included.
//!
//! A body that can move needs mass, its own or that of a body fixed to it.
//! [`ModelBuilder`](rustaerial_model::ModelBuilder) checks that. If the mass is
//! later set to zero in the state, the accelerations are not finite.

mod actuation;
mod attach;
mod collision;
mod constraint;
mod forward;
mod free;
mod hold;
mod kinematics;
mod moment;
mod rotors;
mod sensors;
mod step;
mod tendon;
mod tree;

pub use attach::attach;
pub use collision::Contact;
pub use constraint::SolverReport;
pub use forward::{ActuatorMotion, Mobility, Workspace, forward, motion, step_accelerations};
pub use hold::{Hold, hold};
pub use moment::forward_at_moment;
pub use sensors::measure;
pub use step::{settle_rotors, start_control_systems, step};
pub use tendon::TendonMotion;

#[cfg(test)]
mod tests;
