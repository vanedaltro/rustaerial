//! Controllers for vehicles that rotors carry. All they have to know follows from the model: the
//! [`Airframe`] with its mixer, and from that the gains of the [`Loops`].
//!
//! The elements of a model file, the action levels of learning environments and the people who
//! fly by hand all use these.

mod airframe;
mod lag;
mod loops;
mod stage;
mod vehicle;

pub use airframe::{Airframe, Given, Lifter};
pub use loops::{
    Goal, Loops, MEMORY, default_attitude_gain, default_position_gain, default_rate_gain,
    default_velocity_gain, default_yaw_gain, heading, most_yaw_gain, steps_of,
};
pub use stage::{Controllers, check, let_go};
pub use vehicle::{Vehicle, actuated_bodies, is_free};
