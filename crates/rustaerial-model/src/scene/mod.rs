//! What belongs to a model but does not change how it moves: places, shapes to
//! look at, states to start from.
//!
//! The engine does not read any of it. Viewers, exporters and tools do. Numbers
//! are always `f64`, since nothing here is used in a step.
//!
//! Bodies are given by their number in the compiled [`Model`](crate::Model), and
//! other things by their position in the lists here.

mod keyframe;
mod shape;
mod site;
mod tendon;
mod texture;
mod view;

pub use keyframe::*;
pub use shape::*;
pub use site::*;
pub use tendon::*;
pub use texture::*;
pub use view::*;

/// What a file says about a model beyond what the engine simulates.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Scene {
    /// The name of the model.
    pub name: String,
    /// The limits of each joint in [`Model::joints`](crate::Model::joints), if it
    /// has any.
    pub joint_limits: Vec<Option<JointLimits>>,
    /// The bodies that a program is meant to move, `mocap` in MuJoCo. The engine
    /// keeps them where they are.
    pub guided_bodies: Vec<usize>,
    /// Named places in bodies.
    pub sites: Vec<Site>,
    /// Shapes, in the order of their bodies.
    pub shapes: Vec<Shape>,
    /// How each tendon in [`Model::tendons`](crate::Model::tendons) looks.
    pub tendons: Vec<TendonLook>,
    /// The meshes that shapes use.
    pub meshes: Vec<Mesh>,
    /// The terrain that shapes use.
    pub height_fields: Vec<HeightField>,
    /// The materials that shapes use.
    pub materials: Vec<Material>,
    /// The pictures that materials and lights use.
    pub textures: Vec<Texture>,
    /// Places to look from.
    pub cameras: Vec<Camera>,
    /// Sources of light.
    pub lights: Vec<Light>,
    /// The light of whoever looks.
    pub headlight: Headlight,
    /// States that the model can start from.
    pub keyframes: Vec<Keyframe>,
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
