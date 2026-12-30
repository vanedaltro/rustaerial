//! What belongs to a model but does not change how it moves: places, shapes to
//! look at, states to start from.
//!
//! The engine does not read any of it. Viewers, exporters and tools do. Numbers
//! are always `f64`, since nothing here is used in a step.
//!
//! Bodies are given by their number in the compiled [`Model`](crate::Model), and
//! other things by their position in the lists here.

mod aerial;
mod keyframe;
mod shape;
mod site;

pub use aerial::*;
pub use keyframe::*;
pub use shape::*;
pub use site::*;

/// What a file says about a model beyond what the engine simulates.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    /// The name of the model.
    pub name: String,
    /// The limits of each joint in [`Model::joints`](crate::Model::joints), if it
    /// has any. Not simulated yet.
    pub joint_limits: Vec<Option<JointLimits>>,
    /// The bodies that a program is meant to move, `mocap` in MuJoCo. The engine
    /// keeps them where they are.
    pub guided_bodies: Vec<usize>,
    /// Named places in bodies.
    pub sites: Vec<Site>,
    /// Shapes, in the order of their bodies.
    pub shapes: Vec<Shape>,
    /// The meshes that shapes use.
    pub meshes: Vec<Mesh>,
    /// The materials that shapes use.
    pub materials: Vec<Material>,
    /// Places to look from.
    pub cameras: Vec<Camera>,
    /// Sources of light.
    pub lights: Vec<Light>,
    /// States that the model can start from.
    pub keyframes: Vec<Keyframe>,
    /// Rotors and what else flies.
    pub aerial: Aerial,
}

/// How far a joint can move: in radians, or in metres for a slide joint. For a
/// ball joint `upper` is the largest angle in any direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointLimits {
    /// The smallest position.
    pub lower: f64,
    /// The largest position.
    pub upper: f64,
}
