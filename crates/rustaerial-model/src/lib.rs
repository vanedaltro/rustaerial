//! The model, its state, and the interface for forces.
//!
//! 1. A [`ModelBuilder`] collects [`BodySpec`]s and compiles them into a
//!    [`Model`], which never changes and can be shared.
//! 2. A [`State`] holds everything that differs between copies of a model, for
//!    one copy. Physics works on it.
//! 3. A [`BatchState`] stores the states of many copies.
//! 4. A [`ForceStage`] adds forces to the bodies and joints of one copy. The
//!    integrator runs the [`Stages`] and knows nothing about them.
//!
//! # Conventions
//!
//! As in MuJoCo: SI units; x forward, y left, z up; attitudes are quaternions
//! with the scalar first, from body to world axes. Body 0 is the world. Bodies
//! are in depth-first order, so a parent comes before its children.
//!
//! | Joint | Positions | Velocities |
//! |---|---|---|
//! | free | 3 position in the world, 4 attitude | 3 linear in world axes, 3 angular in body axes |
//! | ball | 4 attitude | 3 angular in body axes |
//! | hinge | 1 angle | 1 |
//! | slide | 1 distance | 1 |

mod batch;
mod builder;
mod error;
mod force;
mod mass;
mod model;
mod state;

#[cfg(test)]
mod tests;

pub use batch::{BatchState, BlockMut, BlocksMut, CopyMut, CopyRef, Lane, LaneMut};
pub use builder::{BodyHandle, BodySpec, EllipsoidSpec, JointSpec, ModelBuilder};
pub use error::{BuildError, Element, MassError, StateError};
pub use force::{
    BodyLoad, BodyMotion, ForceStage, Forces, JointLoad, StageInput, StageKind, Stages,
};
pub use mass::MassProperties;
pub use model::{Body, Ellipsoid, FluidCoefficients, Integrator, Joint, JointKind, Model, Options};
pub use state::{Quantity, RandomKey, State};
