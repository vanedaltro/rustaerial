use rustaerial_math::{Frame, Quat, Real, Vec3};

use super::{ContactParameters, ConvexMesh, Dimensions, HeightFieldSpec, Softness};
use crate::BodyHandle;

/// What a shape is, with its size. Shapes are centred on their position, and the long
/// axis is z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Solid {
    /// Everything below z = 0, without end. Only for bodies that cannot move.
    Plane,
    /// Terrain, by the number that [`add_height_field`] gave.
    ///
    /// [`add_height_field`]: crate::ModelBuilder::add_height_field
    HeightField(usize),
    /// A sphere.
    Sphere {
        /// Its radius.
        radius: f64,
    },
    /// A cylinder with a half sphere at each end.
    Capsule {
        /// The radius of all parts.
        radius: f64,
        /// Half the length of the cylinder.
        half_length: f64,
    },
    /// An ellipsoid.
    Ellipsoid {
        /// Half its lengths.
        semi_axes: Vec3<f64>,
    },
    /// A cylinder.
    Cylinder {
        /// Its radius.
        radius: f64,
        /// Half its length.
        half_length: f64,
    },
    /// A box.
    Box {
        /// Half its lengths.
        half_lengths: Vec3<f64>,
    },
    /// A convex mesh, by the number that [`add_convex_mesh`] gave.
    ///
    /// [`add_convex_mesh`]: crate::ModelBuilder::add_convex_mesh
    Mesh(usize),
}

impl Solid {
    /// Its form without the size.
    #[must_use]
    pub const fn form(&self) -> Form {
        match self {
            Self::Plane => Form::Plane,
            Self::HeightField(_) => Form::HeightField,
            Self::Sphere { .. } => Form::Sphere,
            Self::Capsule { .. } => Form::Capsule,
            Self::Ellipsoid { .. } => Form::Ellipsoid,
            Self::Cylinder { .. } => Form::Cylinder,
            Self::Box { .. } => Form::Box,
            Self::Mesh(_) => Form::Mesh,
        }
    }

    /// Its size as three numbers, see [`Shape::size`].
    pub(super) const fn size(&self) -> Vec3<f64> {
        match *self {
            Self::Plane | Self::HeightField(_) | Self::Mesh(_) => Vec3::new(0.0, 0.0, 0.0),
            Self::Sphere { radius } => Vec3::new(radius, 0.0, 0.0),
            Self::Capsule { radius, half_length } | Self::Cylinder { radius, half_length } => {
                Vec3::new(radius, half_length, 0.0)
            }
            Self::Ellipsoid { semi_axes: size } | Self::Box { half_lengths: size } => size,
        }
    }
}

/// The forms of shapes, in MuJoCo's order. In a [`ShapePair`](super::ShapePair) the
/// first shape has the smaller one, or the same.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Form {
    /// See [`Solid::Plane`].
    Plane,
    /// See [`Solid::HeightField`].
    HeightField,
    /// See [`Solid::Sphere`].
    Sphere,
    /// See [`Solid::Capsule`].
    Capsule,
    /// See [`Solid::Ellipsoid`].
    Ellipsoid,
    /// See [`Solid::Cylinder`].
    Cylinder,
    /// See [`Solid::Box`].
    Box,
    /// See [`Solid::Mesh`].
    Mesh,
}

/// The description of a shape that can touch others. The defaults are MuJoCo's: a
/// shape touches all others.
#[derive(Clone, Debug, PartialEq)]
pub struct ShapeSpec {
    /// Empty, or a name that no other shape has.
    pub name: String,
    /// The body that it is fixed to.
    pub body: BodyHandle,
    /// Its position in the body.
    pub position: Vec3<f64>,
    /// Its attitude in the body. Any length but zero.
    pub attitude: Quat<f64>,
    /// What it is.
    pub solid: Solid,
    /// Two shapes can touch if one of the bits that are set here is also set in
    /// `collision_affinity` of the other. MuJoCo's `contype` and `conaffinity`.
    pub collision_type: u32,
    /// See `collision_type`.
    pub collision_affinity: u32,
    /// In how many directions its contacts push back. The larger number of the two
    /// shapes counts.
    pub dimensions: Dimensions,
    /// The shape with the higher priority alone decides about the dimensions, friction
    /// and softness of a contact.
    pub priority: i32,
    /// Friction against sliding, spinning and rolling. The last two are lengths.
    pub friction: [f64; 3],
    /// How hard its contacts are.
    pub softness: Softness<f64>,
    /// The distance from which on it pushes. Those of the two shapes add up.
    pub margin: f64,
    /// How much farther away a contact is already found, without a force. Those of the
    /// two shapes add up.
    pub gap: f64,
    /// Whether the rays of sensors hit it. They also hit shapes that can touch nothing.
    pub visibility: Visibility<f64>,
}

/// What the rays of sensors see of a shape.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Visibility<T> {
    /// All of it.
    #[default]
    Full,
    /// Nothing. MuJoCo's rays pass through everything whose colour has an opacity of zero.
    Hidden,
    /// Of a plane, only what is up to this far from its middle along its x and y. Zero is
    /// without end. MuJoCo's planes push everywhere, but rays hit them only where they are
    /// drawn. Other shapes are seen as a whole.
    Within([T; 2]),
}

impl Visibility<f64> {
    fn cast<T: Real>(self) -> Visibility<T> {
        match self {
            Self::Full => Visibility::Full,
            Self::Hidden => Visibility::Hidden,
            Self::Within(lengths) => Visibility::Within(lengths.map(T::from_f64)),
        }
    }
}

impl Default for ShapeSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            body: BodyHandle::WORLD,
            position: Vec3::ZERO,
            attitude: Quat::IDENTITY,
            solid: Solid::Plane,
            collision_type: 1,
            collision_affinity: 1,
            dimensions: Dimensions::Sliding,
            priority: 0,
            friction: [1.0, 0.005, 0.0001],
            softness: Softness::default(),
            margin: 0.0,
            gap: 0.0,
            visibility: Visibility::Full,
        }
    }
}

/// Two shapes that can touch whatever else is said about them or their bodies, with
/// their own values for the contact. MuJoCo's `pair`.
#[derive(Clone, Debug, PartialEq)]
pub struct PairSpec {
    /// Empty, or a name that no other pair has.
    pub name: String,
    /// The two shapes, by the numbers that `add_shape` gave.
    pub shapes: [usize; 2],
    /// What holds for their contacts.
    pub parameters: ContactParameters<f64>,
}

impl Default for PairSpec {
    fn default() -> Self {
        Self {
            name: String::new(),
            shapes: [0; 2],
            parameters: ContactParameters {
                dimensions: Dimensions::Sliding,
                friction: [1.0, 1.0, 0.005, 0.0001, 0.0001],
                softness: Softness::default(),
                friction_reference: [0.0; 2],
                margin: 0.0,
                gap: 0.0,
            },
        }
    }
}

/// A shape in a compiled model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape<T> {
    /// The body that it is fixed to.
    pub body: usize,
    /// What it is.
    pub form: Form,
    /// Its place in the body.
    pub frame: Frame<T>,
    /// Its size: the radius of a sphere; the radius and half the length of a capsule or
    /// cylinder; half the lengths of an ellipsoid or box. Zero for the others.
    pub size: Vec3<T>,
    /// The number of its mesh or height field. Zero for the others.
    pub part: usize,
    /// The middle of the box around it, in its own axes.
    pub box_center: Vec3<T>,
    /// Half the lengths of that box. Zero for a plane, which has no end.
    pub box_half_lengths: Vec3<T>,
    /// The radius of the sphere around its position that has all of it inside. Zero for
    /// a plane.
    pub radius: T,
    /// What the rays of sensors see of it.
    pub visibility: Visibility<T>,
}

pub(crate) fn compile_shape<T: Real>(
    spec: &ShapeSpec,
    body: usize,
    meshes: &[ConvexMesh],
    fields: &[HeightFieldSpec],
) -> Shape<T> {
    let size = spec.solid.size();
    let around = |half_lengths: Vec3<f64>| (Vec3::ZERO, half_lengths);
    let (part, (center, half_lengths), radius) = match spec.solid {
        Solid::Plane => (0, around(Vec3::ZERO), 0.0),
        Solid::HeightField(number) => {
            let field = &fields[number];
            let highest = field.heights.iter().copied().fold(0.0, f64::max);
            let [x, y] = field.half_lengths;
            let center = Vec3::new(0.0, 0.0, f64::midpoint(highest, -field.depth));
            let half_lengths = Vec3::new(x, y, f64::midpoint(highest, field.depth));
            let radius = Vec3::new(x, y, highest.max(field.depth)).norm();
            (number, (center, half_lengths), radius)
        }
        Solid::Mesh(number) => {
            let vertices = &meshes[number].vertices();
            let radius = vertices.iter().map(|vertex| vertex.norm()).fold(0.0, f64::max);
            (number, box_around(vertices), radius)
        }
        Solid::Sphere { radius } => (0, around(Vec3::splat(radius)), radius),
        Solid::Capsule { radius, half_length } => {
            let length = radius + half_length;
            (0, around(Vec3::new(radius, radius, length)), length)
        }
        Solid::Cylinder { radius, half_length } => {
            let half_lengths = Vec3::new(radius, radius, half_length);
            (0, around(half_lengths), radius.hypot(half_length))
        }
        Solid::Ellipsoid { semi_axes: s } => (0, around(s), s.x.max(s.y).max(s.z)),
        Solid::Box { half_lengths } => (0, around(half_lengths), half_lengths.norm()),
    };
    Shape {
        body,
        form: spec.solid.form(),
        frame: Frame::new(spec.attitude.normalized().cast(), spec.position.cast()),
        size: size.cast(),
        part,
        box_center: center.cast(),
        box_half_lengths: half_lengths.cast(),
        radius: T::from_f64(radius),
        visibility: spec.visibility.cast(),
    }
}

/// The middle and half the lengths of the box around some points.
fn box_around(points: &[Vec3<f64>]) -> (Vec3<f64>, Vec3<f64>) {
    let (mut lower, mut upper) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for point in points {
        for (axis, value) in point.to_array().into_iter().enumerate() {
            lower[axis] = lower[axis].min(value);
            upper[axis] = upper[axis].max(value);
        }
    }
    let (lower, upper) = (Vec3::from_array(lower), Vec3::from_array(upper));
    ((lower + upper) * 0.5, (upper - lower) * 0.5)
}
