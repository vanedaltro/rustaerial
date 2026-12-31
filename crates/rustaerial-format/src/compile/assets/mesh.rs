//! The mass of meshes, and the axes in which MuJoCo keeps them.
//!
//! Adapted from `mjCMesh::Process` and what it calls in `user_mesh.cc` of MuJoCo
//! 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{Quat, SymMat3, Vec3};
use rustaerial_model::convex_hull;
use rustaerial_model::scene::Mesh;

use super::read::Triangles;
use crate::compile::mass::principal_axes;

type Vector = Vec3<f64>;

/// Areas and volumes below this are nothing. MuJoCo's `mjMINVAL`.
const NOTHING: f64 = 1e-15;

/// Where the search for the principal axes stops, relative to the largest moment.
/// MuJoCo stops early because the vertices have only 32 bits. We must do the same,
/// or the moments would differ by as much.
const AXES_TOLERANCE: f64 = 1e-7;

/// How the mass of a mesh is found, the values of `inertia`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Method {
    /// Every triangle adds the volume between it and the middle, wherever it
    /// faces. Right only if the middle sees all of the surface.
    Legacy,
    /// The volume inside the surface, which must be closed.
    Exact,
    /// The volume inside the hull.
    Convex,
    /// The mass is spread over the surface.
    Shell,
}

/// How a mesh is changed before it is used.
#[derive(Clone, Copy, Debug)]
pub(super) struct Change {
    /// The point that becomes the origin, and the axes there.
    pub origin: Vector,
    pub axes: Quat<f64>,
    pub scale: Vector,
}

/// What shapes need to know of a mesh.
#[derive(Clone, Copy, Debug)]
pub(in crate::compile) struct Extent {
    /// The volume, or the area if the mass is spread over the surface. Times the
    /// density it gives the mass.
    pub amount: f64,
    /// Half the lengths of a box with the same moments of inertia.
    pub half_lengths: Vector,
    /// The corners of the box around all vertices.
    pub lower: Vector,
    pub upper: Vector,
}

/// Moves a mesh to its centre of mass and turns it to its principal axes.
///
/// The error completes the sentence "the mesh ...".
pub(super) fn compile(
    surface: Triangles,
    method: Method,
    change: &Change,
) -> Result<(Mesh, Extent), String> {
    let Triangles { vertices, mut faces, texture_points, mut texture_faces } = surface;
    if vertices.len() < 4 {
        return Err("needs at least four different vertices".into());
    }
    let mut points: Vec<Vector> =
        vertices.iter().map(|vertex| Vector::from_array(vertex.map(f64::from))).collect();
    if method == Method::Exact {
        check_direction(&points, &faces)?;
    }
    let hull_of = |points| {
        convex_hull(points).map_err(|problem| format!("cannot be used: its vertices {problem}"))
    };
    let mut hull = Vec::new();
    if faces.is_empty() {
        faces = hull_of(&points)?;
        if !texture_points.is_empty() {
            texture_faces.clone_from(&faces);
        }
    }
    if method == Method::Convex {
        hull = hull_of(&points)?;
    }

    let Vec3 { x, y, z } = change.scale;
    // A mirrored mesh would have its triangles inside out.
    if x * y * z <= 0.0 {
        for [_, b, c] in faces.iter_mut().chain(&mut texture_faces).chain(&mut hull) {
            std::mem::swap(b, c);
        }
    }
    for point in &mut points {
        *point = change.axes.inverse_rotate(*point - change.origin).component_mul(change.scale);
    }

    let solid = if method == Method::Convex { &hull } else { &faces };
    let (amount, center, tensor) = mass_of(&points, &faces, solid, method)?;
    let (moments, axes) = principal_axes(tensor, AXES_TOLERANCE);
    let Vec3 { x, y, z } = moments;
    if z.is_nan() || z <= 0.0 {
        return Err("has a moment of inertia that is not above zero".into());
    }
    let is_possible = |sum: f64, other: f64| sum >= other * (1.0 - 1e-6) - 1e-9;
    if !(is_possible(x + y, z) && is_possible(x + z, y) && is_possible(y + z, x)) {
        return Err("has moments of inertia that no body can have".into());
    }
    // A flat mesh has no height, which rounding can put below zero.
    let side = |others: f64, own: f64| 0.5 * (6.0 * (others - own).max(0.0) / amount).sqrt();
    let half_lengths = Vector::new(side(y + z, x), side(x + z, y), side(x + y, z));

    let (mut lower, mut upper) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for point in &mut points {
        *point = axes.inverse_rotate(*point - center);
        for (axis, value) in point.to_array().into_iter().enumerate() {
            lower[axis] = lower[axis].min(value);
            upper[axis] = upper[axis].max(value);
        }
    }
    let (lower, upper) = (Vector::from_array(lower), Vector::from_array(upper));
    if ![half_lengths, lower, upper, center].into_iter().all(Vector::is_finite) {
        return Err("is too large or too flat to have a mass".into());
    }
    let mesh = Mesh {
        name: String::new(),
        position: center,
        attitude: axes,
        vertices: points.into_iter().map(Vector::cast).collect(),
        triangles: faces,
        texture_points,
        texture_triangles: texture_faces,
    };
    Ok((mesh, Extent { amount, half_lengths, lower, upper }))
}

/// Refuses surfaces on which two neighbours face to different sides.
fn check_direction(points: &[Vector], faces: &[[u32; 3]]) -> Result<(), String> {
    let mut edges = Vec::new();
    for &[a, b, c] in faces {
        if Triangle::new(points, [a, b, c]).area > NOTHING.sqrt() {
            edges.extend([(a, b), (b, c), (c, a)]);
        }
    }
    edges.sort_unstable();
    match edges.array_windows().find(|[one, next]| one == next) {
        Some([(a, b), _]) => Err(format!(
            "has triangles that face to different sides, at the vertices {a} and {b}; 'inertia' \
             must be 'legacy', 'convex' or 'shell' for it"
        )),
        None => Ok(()),
    }
}

/// The amount, the centre and the inertia about the centre with a density of one.
fn mass_of(
    points: &[Vector],
    faces: &[[u32; 3]],
    solid: &[[u32; 3]],
    method: Method,
) -> Result<(f64, Vector, SymMat3<f64>), String> {
    // The middle of the surface.
    let mut area = 0.0;
    let mut middle = Vector::ZERO;
    for &face in faces {
        let triangle = Triangle::new(points, face);
        area += triangle.area;
        middle += triangle.center * triangle.area;
    }
    if area.is_nan() || area < NOTHING {
        return Err("has a surface that is too small".into());
    }
    let middle = middle * (1.0 / area);

    // The part of each triangle, as seen from a point.
    let part = |triangle: &Triangle, from: Vector| {
        let volume = (triangle.center - from).dot(triangle.normal) * triangle.area / 3.0;
        match method {
            Method::Shell => triangle.area,
            Method::Legacy => volume.abs(),
            Method::Exact | Method::Convex => volume,
        }
    };
    let mut amount = 0.0;
    let mut center = Vector::ZERO;
    for &face in solid {
        let triangle = Triangle::new(points, face);
        let part = part(&triangle, middle);
        amount += part;
        center += (triangle.center * 0.75 + middle * 0.25) * part;
    }
    if amount.is_nan() || amount < NOTHING {
        return Err(if amount < 0.0 {
            "has a volume below zero, so its triangles face to the inside".into()
        } else {
            "has a volume that is too small; 'inertia' can be 'shell' for it".into()
        });
    }
    let center = center * (1.0 / amount);

    let share = if method == Method::Shell { 12.0 } else { 20.0 };
    let mut amount = 0.0;
    let mut products = [0.0; 6];
    for &face in solid {
        let triangle = Triangle::new(points, face);
        let part = part(&triangle, center);
        amount += part;
        let [d, e, f] = face.map(|corner| (points[corner as usize] - center).to_array());
        let pairs = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];
        for (product, (i, j)) in products.iter_mut().zip(pairs) {
            let same = d[i] * d[j] + e[i] * e[j] + f[i] * f[j];
            let mixed =
                d[i] * e[j] + d[j] * e[i] + d[i] * f[j] + d[j] * f[i] + e[i] * f[j] + e[j] * f[i];
            *product += part / share * (2.0 * same + mixed);
        }
    }
    let [xx, yy, zz, xy, xz, yz] = products;
    let tensor = SymMat3 { xx: yy + zz, yy: xx + zz, zz: xx + yy, xy: -xy, xz: -xz, yz: -yz };
    Ok((amount, center, tensor))
}

struct Triangle {
    center: Vector,
    /// Length one, except for triangles without area.
    normal: Vector,
    area: f64,
}

impl Triangle {
    fn new(points: &[Vector], corners: [u32; 3]) -> Self {
        let [a, b, c] = corners.map(|corner| points[corner as usize]);
        let center = (a + b + c) * (1.0 / 3.0);
        let normal = (b - a).cross(c - a);
        let length = normal.norm();
        if length < NOTHING {
            return Self { center, normal, area: 0.0 };
        }
        Self { center, normal: normal * (1.0 / length), area: 0.5 * length }
    }
}
