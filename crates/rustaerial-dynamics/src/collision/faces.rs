//! Several points for shapes that touch with flat faces or straight edges.
//!
//! With one point, a box on a slope would tip over it from step to step. So if both
//! shapes have a face where they touch, or one a face and the other an edge along it, the
//! part of one that is over the other gives up to four points.
//!
//! What counts as flat, and which points are taken, is adapted from `mjc_multicontact` in
//! `engine_collision_gjk.c` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use std::ops::Range;

use rustaerial_math::{Real, Vec3};
use rustaerial_model::Model;

use super::Point;
use super::convex::{Core, Kind, Touch};

/// The cosine of the largest angle between two faces that touch as such, 5.1 degrees.
const FLAT: f64 = 0.996;
/// The sine of the largest angle between an edge and a face, 5.1 degrees too.
const LEVEL: f64 = 0.0888;
/// The end of a cylinder counts as a polygon with so many corners.
const ROUND: usize = 16;

/// Memory for polygons, and for the result.
#[derive(Clone, Debug)]
pub(crate) struct Memory<T> {
    /// The face of the first shape.
    face: Vec<Vec3<T>>,
    /// The face of the second shape, or what is left of it.
    pub polygon: Vec<Vec3<T>>,
    /// Swapped with `polygon` when that is cut.
    pub spare: Vec<Vec3<T>>,
    /// The most corners that `spare` may get. This is not its capacity, which a copy of
    /// a list does not keep.
    pub most: usize,
    /// The points that [`spread`] found.
    pub found: Vec<Point<T>>,
}

impl<T: Real> Memory<T> {
    pub fn new(model: &Model<T>) -> Self {
        let largest = model.mesh_faces().iter().map(|face| face.corners.len()).max();
        // Each side of one face can add a corner to the other.
        let most = 2 * largest.unwrap_or(0).max(ROUND);
        let list = || Vec::with_capacity(most);
        Self { face: list(), polygon: list(), spare: list(), most, found: Vec::with_capacity(4) }
    }

    pub fn none() -> Self {
        let list = Vec::new;
        Self { face: list(), polygon: list(), spare: list(), most: 0, found: Vec::new() }
    }
}

/// Puts the points into `memory.found`: those of faces and edges if there are some and
/// `several` is set, or else the one of `touch`.
pub(super) fn spread<T: Real>(
    first: &Core<'_, T>,
    second: &Core<'_, T>,
    touch: &Touch<T>,
    reach: T,
    several: bool,
    memory: &mut Memory<T>,
) {
    memory.found.clear();
    if several {
        let Memory { face: a, polygon: b, spare, most, found } = memory;
        let flat = T::from_f64(FLAT);
        let of_first = first.face(touch.normal, a).filter(|up| up.dot(touch.normal) > flat);
        let of_second = second.face(-touch.normal, b).filter(|down| down.dot(touch.normal) < -flat);
        match (of_first, of_second) {
            (Some(up), Some(down)) if up.dot(down) < -flat => {
                clip(up, a, b, spare, *most);
                let from = a[0];
                let depth = |corner: Vec3<T>| up.dot(corner - from);
                b.retain(|&corner| depth(corner) <= reach);
                let (chosen, count) = widest_four(b.len(), 0..b.len(), |index| b[index]);
                for &index in &chosen[..count] {
                    let corner = b[index];
                    let distance = depth(corner) * -up.dot(down);
                    let below = corner - up * depth(corner);
                    found.push(Point {
                        position: below - down * (distance * T::HALF),
                        normal: -down,
                        distance,
                        tangent: Vec3::ZERO,
                    });
                }
            }
            _ => {
                if let Some(down) = of_second {
                    along_edge(first, down, b, reach, -T::ONE, found);
                }
                if found.is_empty()
                    && let Some(up) = of_first
                {
                    along_edge(second, up, a, reach, T::ONE, found);
                }
            }
        }
    }
    if memory.found.is_empty() {
        memory.found.push(touch.middle());
    }
}

/// Adds the ends of the part of an edge of a shape that is over the face of the other.
/// `sign` is one if the face belongs to the first shape.
fn along_edge<T: Real>(
    shape: &Core<'_, T>,
    up: Vec3<T>,
    face: &[Vec3<T>],
    reach: T,
    sign: T,
    found: &mut Vec<Point<T>>,
) {
    let Some([start, end]) = shape.edge(up) else { return };
    let along = end - start;
    let (mut from, mut to) = (T::ZERO, T::ONE);
    for (index, &corner) in face.iter().enumerate() {
        let next = face[(index + 1) % face.len()];
        let out = (next - corner).cross(up);
        let (height, slope) = (out.dot(start - corner), out.dot(along));
        if slope == T::ZERO {
            if height > T::ZERO {
                return;
            }
            continue;
        }
        let part = -height / slope;
        if slope > T::ZERO {
            to = part.select_less(to, part, to);
        } else {
            from = from.select_less(part, part, from);
        }
    }
    if from > to {
        return;
    }
    let count = if to - from > T::EPSILON * T::from_f64(16.0) { 2 } else { 1 };
    for part in [from, to].into_iter().take(count) {
        let point = start + along * part;
        let height = up.dot(point - face[0]);
        let distance = height - shape.radius;
        if distance <= reach {
            found.push(Point {
                position: point - up * (height - distance * T::HALF),
                normal: up * sign,
                distance,
                tangent: Vec3::ZERO,
            });
        }
    }
}

/// Cuts off all of a polygon that is not over a face with the normal `up`.
fn clip<T: Real>(
    up: Vec3<T>,
    face: &[Vec3<T>],
    polygon: &mut Vec<Vec3<T>>,
    spare: &mut Vec<Vec3<T>>,
    most: usize,
) {
    for (index, &corner) in face.iter().enumerate() {
        let out = (face[(index + 1) % face.len()] - corner).cross(up);
        cut(polygon, spare, most, corner, out);
    }
}

/// Cuts off the part of a polygon that is outside of a plane: I. E. Sutherland, G. W.
/// Hodgman, "Reentrant polygon clipping", *Communications of the ACM* 17 (1), 1974.
/// `most` is [`Memory::most`].
pub(super) fn cut<T: Real>(
    polygon: &mut Vec<Vec3<T>>,
    spare: &mut Vec<Vec3<T>>,
    most: usize,
    corner: Vec3<T>,
    out: Vec3<T>,
) {
    // Edges of equal boxes on each other lie in the plane. Without the slack, rounding
    // would cut them at a random place, and the points would jump from step to step.
    let first = polygon.first().copied().unwrap_or(Vec3::ZERO);
    let size = out.dot(out) * (corner.dot(corner) + first.dot(first) + out.dot(out));
    let slack = T::EPSILON * T::from_f64(16.0) * size.sqrt();
    let height = |point: Vec3<T>| {
        let height = out.dot(point - corner);
        if height.abs() <= slack { T::ZERO } else { height }
    };
    if polygon.iter().all(|&point| height(point) <= T::ZERO) {
        return;
    }
    spare.clear();
    // Rounding cannot make more than the memory has room for.
    let mut add = |point: Vec3<T>| {
        if spare.len() < most {
            spare.push(point);
        }
    };
    for (index, &point) in polygon.iter().enumerate() {
        let next = polygon[(index + 1) % polygon.len()];
        let (here, there) = (height(point), height(next));
        if here <= T::ZERO {
            add(point);
        }
        if (here < T::ZERO && there > T::ZERO) || (here > T::ZERO && there < T::ZERO) {
            add(point + (next - point) * (here / (here - there)));
        }
    }
    std::mem::swap(polygon, spare);
}

/// Four corners of a convex polygon that are far apart, and how many of them count, if it
/// has fewer. It goes around the polygon with a quadrilateral as long as that gets
/// larger, beginning at each corner in `starts`.
///
/// Adapted from `hull4` in `engine_collision_gjk.c` and `hull4f` in
/// `engine_collision_convex.c` of MuJoCo 4.2.0.
pub(super) fn widest_four<T: Real>(
    count: usize,
    starts: Range<usize>,
    corner: impl Fn(usize) -> Vec3<T>,
) -> ([usize; 4], usize) {
    let next = |index: usize| (index + 1) % count;
    let area = |[a, b, c, d]: [usize; 4]| {
        let cross = (corner(a) - corner(c)).cross(corner(b) - corner(d));
        cross.dot(cross)
    };
    if count <= 4 {
        return ([0, 1, 2, 3], count);
    }
    let first = starts.start;
    let mut now = [0, 1, 2, 3].map(|step| (first + step) % count);
    let (mut best, mut most) = (now, area(now));
    for start in starts {
        now[0] = start;
        // All four stay different and in order.
        for at in 1..4 {
            if now[at] == now[at - 1] {
                now[at] = next(now[at]);
            }
        }
        // Moves one corner ahead as long as that makes the area larger.
        let mut advance = |now: &mut [usize; 4], at: usize| {
            let mut moved = *now;
            moved[at] = next(now[at]);
            let is_free = moved[at] != now[(at + 1) % 4];
            let larger = area(moved);
            if is_free && larger > most {
                (*now, best, most) = (moved, moved, larger);
                return true;
            }
            false
        };
        while advance(&mut now, 3) {
            while advance(&mut now, 2) {}
            while advance(&mut now, 1) {}
        }
    }
    (best, 4)
}

impl<T: Real> Core<'_, T> {
    /// The normal of the flat face that looks the most in a direction, and its corners,
    /// against the clock as seen from outside. None for shapes without faces.
    fn face(&self, direction: Vec3<T>, corners: &mut Vec<Vec3<T>>) -> Option<Vec3<T>> {
        corners.clear();
        let d = self.pose.rotation.transpose_mul(direction);
        let sided = |value: T| if value < T::ZERO { -T::ONE } else { T::ONE };
        let normal = match &self.kind {
            Kind::Point | Kind::Line(_) | Kind::Ellipsoid(_) => return None,
            Kind::Cylinder(radius, length) => {
                let sign = sided(d.z);
                // The sine and cosine of the angles of the corners.
                let half = T::HALF.sqrt();
                let (s, c) = (T::from_f64(0.38268343236509), T::from_f64(0.923879532511287));
                let quarter = [(T::ONE, T::ZERO), (c, s), (half, half), (s, c)];
                for turn in 0..4 {
                    for (x, y) in quarter {
                        let (x, y) = match turn {
                            0 => (x, y),
                            1 => (-y, x),
                            2 => (-x, -y),
                            _ => (y, -x),
                        };
                        corners.push(Vec3::new(x * *radius, y * *radius * sign, *length * sign));
                    }
                }
                Vec3::new(T::ZERO, T::ZERO, sign)
            }
            Kind::Box(half) => {
                let (size, values) = (half.to_array(), d.to_array());
                let [x, y, z] = values.map(T::abs);
                let axis = if x >= y && x >= z {
                    0
                } else if y >= z {
                    1
                } else {
                    2
                };
                let sign = sided(values[axis]);
                let (next, last) = ((axis + 1) % 3, (axis + 2) % 3);
                for (u, v) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
                    let mut corner = [T::ZERO; 3];
                    corner[axis] = size[axis] * sign;
                    corner[next] = size[next] * T::from_f64(u);
                    corner[last] = size[last] * T::from_f64(v) * sign;
                    corners.push(Vec3::from_array(corner));
                }
                let mut normal = [T::ZERO; 3];
                normal[axis] = sign;
                Vec3::from_array(normal)
            }
            Kind::Mesh { vertices, faces, corners: all } => {
                let mut best = &faces[0];
                for face in &faces[1..] {
                    if face.normal.dot(d) > best.normal.dot(d) {
                        best = face;
                    }
                }
                let numbers = &all[best.corners.clone()];
                corners.extend(numbers.iter().map(|&corner| vertices[corner as usize]));
                best.normal
            }
            Kind::Prism(top, _) => {
                corners.extend(top);
                top_normal(top)
            }
        };
        for corner in corners {
            *corner = self.pose.point_to_parent(*corner);
        }
        Some(self.pose.rotation * normal)
    }

    /// The ends of an edge that lies nearly flat on a face with the normal `up` below the
    /// shape, without the radius of the shape.
    fn edge(&self, up: Vec3<T>) -> Option<[Vec3<T>; 2]> {
        let d = self.pose.rotation.transpose_mul(-up);
        let level = T::from_f64(LEVEL);
        let is_level = |along: Vec3<T>| along.dot(d).abs() < level * along.norm();
        let ends = match &self.kind {
            Kind::Point | Kind::Ellipsoid(_) => return None,
            Kind::Line(length) => {
                let end = Vec3::new(T::ZERO, T::ZERO, *length);
                [-end, end]
            }
            Kind::Cylinder(radius, length) => {
                let sideways = (d.x * d.x + d.y * d.y).sqrt();
                let scale = *radius / sideways;
                let side = Vec3::new(d.x * scale, d.y * scale, T::ZERO);
                let end = Vec3::new(T::ZERO, T::ZERO, *length);
                [side - end, side + end]
            }
            Kind::Box(half) => {
                let lowest = |value: T, half: T| if value < T::ZERO { -half } else { half };
                let corner =
                    Vec3::new(lowest(d.x, half.x), lowest(d.y, half.y), lowest(d.z, half.z));
                let mut other = corner;
                let [x, y, z] = d.to_array().map(T::abs);
                if x <= y && x <= z {
                    other.x = -other.x;
                } else if y <= z {
                    other.y = -other.y;
                } else {
                    other.z = -other.z;
                }
                [corner, other]
            }
            Kind::Mesh { vertices, faces, corners } => {
                let mut lowest = 0;
                for (number, vertex) in vertices.iter().enumerate() {
                    if vertex.dot(d) > vertices[lowest].dot(d) {
                        lowest = number;
                    }
                }
                let sides = faces.iter().flat_map(|face| {
                    let corners = &corners[face.corners.clone()];
                    let next = corners.iter().cycle().skip(1);
                    corners.iter().zip(next).map(|(&a, &b)| [a as usize, b as usize])
                });
                // Each edge belongs to two faces, once in each direction.
                let from_lowest = sides.filter(|side| side[0] == lowest);
                flattest(from_lowest.map(|side| side.map(|corner| vertices[corner])), d)?
            }
            Kind::Prism([a, b, c], _) => {
                let lowest =
                    |from: Vec3<T>| [a, b, c].iter().all(|corner| corner.dot(d) <= from.dot(d));
                let sides = [[a, b], [b, c], [c, a], [b, a], [c, b], [a, c]];
                let sides = sides.into_iter().map(|side| side.map(|corner| *corner));
                flattest(sides.filter(|side| lowest(side[0])), d)?
            }
        };
        let [start, end] = ends;
        (is_level(end - start) && start.is_finite())
            .then(|| ends.map(|end| self.pose.point_to_parent(end)))
    }
}

/// The normal of the triangle at the top of a prism.
pub(super) fn top_normal<T: Real>([a, b, c]: &[Vec3<T>; 3]) -> Vec3<T> {
    let normal = (*b - *a).cross(*c - *a);
    normal * (T::ONE / normal.norm())
}

/// The edge that is the least along a direction.
///
/// This differs from MuJoCo on purpose: it can take another edge that is level enough, so
/// its second point can be elsewhere. The most level one does not depend on the order of
/// the edges.
fn flattest<T: Real>(
    edges: impl Iterator<Item = [Vec3<T>; 2]>,
    direction: Vec3<T>,
) -> Option<[Vec3<T>; 2]> {
    let mut best = None;
    for [start, end] in edges {
        let along = end - start;
        let slope = along.dot(direction).abs() / along.norm();
        if best.is_none_or(|(least, _)| slope < least) {
            best = Some((slope, [start, end]));
        }
    }
    best.map(|(_, edge)| edge)
}
