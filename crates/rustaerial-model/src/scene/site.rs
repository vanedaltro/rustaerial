use rustaerial_math::{Quat, Vec3};

use super::ShapeKind;

/// A place in a body, for example where a thruster or a sensor is.
#[derive(Clone, Debug, PartialEq)]
pub struct Site {
    /// Empty, or a name that no other site has.
    pub name: String,
    /// The number of the body. 0 is the world.
    pub body: usize,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. Length one.
    pub attitude: Quat<f64>,
    /// The space that it covers.
    pub kind: ShapeKind,
}
