use rustaerial_math::{Quat, Vec3};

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
}

/// How a surface looks.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Material {
    /// Its name.
    pub name: String,
    /// Red, green, blue and opacity, from 0 to 1.
    pub color: [f64; 4],
}

/// A place to look from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Camera {
    /// Empty, or a name that no other camera has.
    pub name: String,
    /// The number of the body. 0 is the world.
    pub body: usize,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. It looks along -z, with y up. Length one.
    pub attitude: Quat<f64>,
    /// The angle between the top and the bottom of its picture, in radians.
    pub field_of_view: f64,
    /// Whether it follows a body.
    pub aim: Aim,
}

/// How a camera or a light moves. Its position and attitude are those in the
/// reference pose of the model.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Aim {
    /// With its body.
    #[default]
    Fixed,
    /// It keeps its attitude in the world and its distance to its body.
    Track,
    /// The same, but the distance to the centre of mass of its body and of all
    /// bodies on it.
    TrackCenter,
    /// Its position moves with its body, and it looks at the origin of another.
    Body(usize),
    /// The same, but it looks at the centre of mass of the other body and of all
    /// bodies on it.
    BodyCenter(usize),
}

/// A source of light.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Light {
    /// Empty, or a name that no other light has.
    pub name: String,
    /// The number of the body. 0 is the world.
    pub body: usize,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Where it shines to, in body axes. Length one.
    pub direction: Vec3<f64>,
    /// How its light spreads.
    pub kind: LightKind,
    /// Whether it follows a body.
    pub aim: Aim,
}

/// The kinds of light.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum LightKind {
    /// In a cone.
    #[default]
    Spot,
    /// Everywhere in the same direction, like that of the sun.
    Directional,
    /// To all sides.
    Point,
    /// From all sides, as a picture shows them.
    Image,
}
