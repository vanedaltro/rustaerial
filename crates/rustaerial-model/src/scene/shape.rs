use rustaerial_math::{Quat, Vec3};

use super::TextureRole;
use crate::HeightFieldSpec;

/// A shape that is fixed to a body, to look at and to collide with.
#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    /// Empty, or a name that no other shape has.
    pub name: String,
    /// The number of the body. 0 is the world.
    pub body: usize,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. Length one.
    pub attitude: Quat<f64>,
    /// What it is, with its size.
    pub kind: ShapeKind,
    /// Red, green, blue and opacity, from 0 to 1. That of the material if the
    /// shape has none of its own.
    pub color: [f64; 4],
    /// Its material in [`Scene::materials`](super::Scene::materials).
    pub material: Option<usize>,
    /// The group by which viewers show and hide shapes.
    pub group: i32,
    /// What it collides with: two shapes can touch if one of the bits that are set
    /// here is also set in `collision_affinity` of the other.
    pub collision_type: u32,
    /// See `collision_type`.
    pub collision_affinity: u32,
    /// Whether it keeps light from others.
    pub casts_shadow: bool,
}

/// The kinds of shapes. They are centred on their position.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShapeKind {
    /// The plane z = 0, which is only shown up to these distances along x and y.
    /// Zero means without end.
    Plane {
        /// Half the lengths that are shown.
        shown: [f64; 2],
    },
    /// A sphere.
    Sphere {
        /// Its radius.
        radius: f64,
    },
    /// A cylinder along z with a half sphere at each end.
    Capsule {
        /// The radius of all parts.
        radius: f64,
        /// Half the length of the cylinder.
        half_length: f64,
    },
    /// A cylinder along z.
    Cylinder {
        /// Its radius.
        radius: f64,
        /// Half its length.
        half_length: f64,
    },
    /// An ellipsoid.
    Ellipsoid {
        /// Half its lengths.
        semi_axes: Vec3<f64>,
    },
    /// A box.
    Box {
        /// Half its lengths.
        half_lengths: Vec3<f64>,
    },
    /// A mesh in [`Scene::meshes`](super::Scene::meshes).
    Mesh {
        /// Its position in that list.
        mesh: usize,
    },
    /// Terrain in [`Scene::height_fields`](super::Scene::height_fields).
    HeightField {
        /// Its position in that list.
        field: usize,
    },
}

/// Terrain.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HeightField {
    /// Its name.
    pub name: String,
    /// Its size and heights.
    pub grid: HeightFieldSpec,
}

/// A surface of triangles, moved so that its centre of mass is the origin and its
/// principal axes of inertia are x, y and z.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Mesh {
    /// Its name.
    pub name: String,
    /// Its centre of mass in the axes of its file, after `refpos`, `refquat` and
    /// `scale`.
    pub position: Vec3<f64>,
    /// Turns the axes of the mesh into those of its file. Length one.
    pub attitude: Quat<f64>,
    /// The corners of the triangles. Files have no more than 32 bits either.
    pub vertices: Vec<Vec3<f32>>,
    /// The three corners of each triangle, against the clock as seen from
    /// outside.
    pub triangles: Vec<[u32; 3]>,
    /// Places in a flat picture: from its left edge to the right, and from the top down,
    /// each from 0 to 1. Empty for a mesh that has none.
    pub texture_points: Vec<[f32; 2]>,
    /// The three places in `texture_points` that belong to the corners of each triangle.
    /// Empty if there are none.
    pub texture_triangles: Vec<[u32; 3]>,
}

/// How a surface looks.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Its name.
    pub name: String,
    /// Red, green, blue and opacity, from 0 to 1.
    pub color: [f64; 4],
    /// How much of its colour it shines by itself.
    pub emission: f64,
    /// How strongly it reflects, from 0 to 1.
    pub specular: f64,
    /// How small its highlights are, from 0 to 1. Only for a surface without `roughness`.
    pub shininess: f64,
    /// From 0 for paint and plastic to 1 for bare metal, if the file says it.
    pub metallic: Option<f64>,
    /// From 0 for a mirror to 1 for chalk, if the file says it.
    pub roughness: Option<f64>,
    /// How much of what is around it can be seen in it, from 0 to 1.
    pub reflectance: f64,
    /// Its pictures, as positions in [`Scene::textures`](super::Scene::textures), with what
    /// each says. A role is there at most once.
    pub textures: Vec<(TextureRole, usize)>,
    /// How often a flat picture is repeated along each of its axes: over the shape, or over
    /// two metres if `is_texture_uniform`.
    pub texture_repeat: [f64; 2],
    /// Whether the size of the shape counts for the place of its texture.
    pub is_texture_uniform: bool,
}

/// White, with the values that MuJoCo takes where a file has none.
impl Default for Material {
    fn default() -> Self {
        Self {
            name: String::new(),
            color: [1.0; 4],
            emission: 0.0,
            specular: 0.5,
            shininess: 0.5,
            metallic: None,
            roughness: None,
            reflectance: 0.0,
            textures: Vec::new(),
            texture_repeat: [1.0; 2],
            is_texture_uniform: false,
        }
    }
}
