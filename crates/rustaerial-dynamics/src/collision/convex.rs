//! Where two convex shapes touch.
//!
//! [`touch`] works for every shape that can say which of its points is the farthest in a
//! direction ([`Core::support`]). It first looks for the shortest way between both
//! ([`gjk`]). If there is none, because they overlap, it looks for the shortest way out
//! ([`epa`]).
//!
//! Spheres and capsules are points and lines here, with a radius that is added at the
//! end. So nearly all of their contacts need only the first search, which is faster and
//! more exact. This and the meaning of the options follow `mjc_ccd` in
//! `engine_collision_gjk.c` of MuJoCo 4.2.0, see THIRD-PARTY.md.
//!
//! Why this is not `parry3d` is in `openspec/changes/archive/2026-12-30-add-contact/design.md`.

use rustaerial_math::{Frame, Real, Vec3};
use rustaerial_model::{Form, MeshFace, Model};

use super::gjk::{self, Vertex};
use super::{Placed, Point, epa};

/// A convex shape without its radius, at its place.
#[derive(Clone, Debug)]
pub(super) struct Core<'a, T> {
    pub kind: Kind<'a, T>,
    pub pose: Frame<T>,
    /// The surface is this far outside.
    pub radius: T,
    /// The radius of the sphere around all of it.
    pub size: T,
}

/// What a [`Core`] is, in its own axes.
#[derive(Clone, Debug)]
pub(super) enum Kind<'a, T> {
    /// A sphere without its radius.
    Point,
    /// A capsule without its radius: half the length of a line along z.
    Line(T),
    /// Half the lengths.
    Ellipsoid(Vec3<T>),
    /// The radius and half the length.
    Cylinder(T, T),
    /// Half the lengths.
    Box(Vec3<T>),
    Mesh {
        vertices: &'a [Vec3<T>],
        faces: &'a [MeshFace<T>],
        /// The corners of all faces.
        corners: &'a [u32],
    },
    /// A piece of terrain: a triangle, against the clock as seen from above, and all
    /// below it down to this z.
    Prism([Vec3<T>; 3], T),
}

impl<'a, T: Real> Core<'a, T> {
    /// That of any shape but a plane or a height field, which have no [`Core`]: a height
    /// field is made of prisms.
    pub fn new(model: &'a Model<T>, placed: &Placed<'_, T>) -> Self {
        let shape = placed.shape;
        let Vec3 { x, y, .. } = shape.size;
        let (kind, radius) = match shape.form {
            Form::Plane | Form::HeightField | Form::Sphere => (Kind::Point, x),
            Form::Capsule => (Kind::Line(y), x),
            Form::Ellipsoid => (Kind::Ellipsoid(shape.size), T::ZERO),
            Form::Cylinder => (Kind::Cylinder(x, y), T::ZERO),
            Form::Box => (Kind::Box(shape.size), T::ZERO),
            Form::Mesh => {
                let part = &model.meshes()[shape.part];
                let mesh = Kind::Mesh {
                    vertices: &model.mesh_vertices()[part.vertices.clone()],
                    faces: &model.mesh_faces()[part.faces.clone()],
                    corners: model.mesh_corners(),
                };
                (mesh, T::ZERO)
            }
        };
        Self { kind, pose: placed.pose, radius, size: shape.radius }
    }

    /// A point inside.
    pub fn center(&self) -> Vec3<T> {
        match &self.kind {
            Kind::Prism([a, b, c], _) => {
                self.pose.point_to_parent((*a + *b + *c) * T::from_f64(1.0 / 3.0))
            }
            _ => self.pose.position,
        }
    }

    /// The point that is the farthest in a direction of length one, in the world. One of
    /// them, if there are several.
    pub fn support(&self, direction: Vec3<T>) -> Vec3<T> {
        let d = self.pose.rotation.transpose_mul(direction);
        let sided = |value: T, length: T| if value < T::ZERO { -length } else { length };
        let own = match &self.kind {
            Kind::Point => return self.pose.position,
            Kind::Line(length) => Vec3::new(T::ZERO, T::ZERO, sided(d.z, *length)),
            Kind::Ellipsoid(half) => {
                let scaled = d.component_mul(*half);
                let length = scaled.norm();
                if length > T::ZERO {
                    scaled.component_mul(*half) * (T::ONE / length)
                } else {
                    Vec3::ZERO
                }
            }
            Kind::Cylinder(radius, length) => {
                let sideways = (d.x * d.x + d.y * d.y).sqrt();
                // Straight up, the middle of the end is as far as all others.
                let scale =
                    if sideways > T::from_f64(1e-15) { *radius / sideways } else { T::ZERO };
                Vec3::new(d.x * scale, d.y * scale, sided(d.z, *length))
            }
            Kind::Box(half) => {
                Vec3::new(sided(d.x, half.x), sided(d.y, half.y), sided(d.z, half.z))
            }
            Kind::Mesh { vertices, .. } => farthest(vertices, d),
            Kind::Prism(top, bottom) => {
                let point = farthest(top, d);
                if d.z < T::ZERO {
                    // Below, only the place matters. Heights do not.
                    let flat = Vec3::new(d.x, d.y, T::ZERO);
                    Vec3 { z: *bottom, ..farthest(top, flat) }
                } else {
                    point
                }
            }
        };
        self.pose.point_to_parent(own)
    }
}

fn farthest<T: Real>(points: &[Vec3<T>], direction: Vec3<T>) -> Vec3<T> {
    let mut best = points[0];
    let mut most = best.dot(direction);
    for &point in &points[1..] {
        let far = point.dot(direction);
        if far > most {
            (best, most) = (point, far);
        }
    }
    best
}

/// When the searches stop.
#[derive(Clone, Copy, Debug)]
pub(super) struct Effort<T> {
    pub iterations: usize,
    pub tolerance: T,
    /// About the rounding error of a distance between both shapes.
    pub rounding: T,
}

impl<T: Real> Effort<T> {
    fn new(model: &Model<T>, first: &Core<'_, T>, second: &Core<'_, T>) -> Self {
        let options = &model.options().constraints;
        let rounding = (first.size + second.size) * T::EPSILON * T::from_f64(8.0);
        let smaller = if first.size < second.size { first.size } else { second.size };
        // The option is meant for things of about a metre.
        let wanted = smaller * T::from_f64(1e-4);
        let wanted = wanted.select_less(options.convex_tolerance, wanted, options.convex_tolerance);
        Self {
            iterations: options.convex_iterations.clamp(1, epa::MOST_ITERATIONS),
            // Rounding can make a search go on for ever, if it wants more than there is.
            tolerance: wanted.select_less(rounding, rounding, wanted),
            rounding,
        }
    }
}

/// Where two shapes are the closest, or overlap the least.
#[derive(Clone, Copy, Debug)]
pub(super) struct Touch<T> {
    /// From the first shape to the second. Length one.
    pub normal: Vec3<T>,
    /// The points of the two surfaces.
    pub surfaces: [Vec3<T>; 2],
    /// Below zero if the shapes overlap.
    pub distance: T,
}

impl<T: Real> Touch<T> {
    /// The middle between both surfaces.
    pub fn middle(&self) -> Point<T> {
        let [first, second] = self.surfaces;
        Point {
            position: (first + second) * T::HALF,
            normal: self.normal,
            distance: self.distance,
            tangent: Vec3::ZERO,
        }
    }
}

/// Where two shapes touch, or none if they are farther apart than `reach`.
pub(super) fn touch<T: Real>(
    model: &Model<T>,
    first: &Core<'_, T>,
    second: &Core<'_, T>,
    reach: T,
    memory: &mut epa::Memory<T>,
) -> Option<Touch<T>> {
    let effort = Effort::new(model, first, second);
    let radii = first.radius + second.radius;
    let nearest = gjk::nearest(first, second, reach + radii, effort)?;
    let distance = nearest.between.norm();
    let (normal, [a, b], distance) = if distance > effort.tolerance {
        let Vertex { first, difference } = nearest.simplex.at(nearest.weights);
        (nearest.between * (-T::ONE / distance), [first, first - difference], distance)
    } else {
        epa::way_out(first, second, &nearest.simplex, effort, memory)
    };
    let distance = distance - radii;
    let surfaces = [a + normal * first.radius, b - normal * second.radius];
    (distance <= reach).then_some(Touch { normal, surfaces, distance })
}
