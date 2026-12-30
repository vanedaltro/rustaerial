//! The smallest convex surface around points.
//!
//! This is the quickhull method: it begins with four points, and as long as a
//! point is outside a triangle, the triangles that the point can see are replaced
//! by a cone to it. MuJoCo uses the library Qhull for this. Only the mass and the
//! outline of the result matter here, which do not depend on how flat faces are
//! cut into triangles, so these lines do instead of a dependency.
//!
//! The usual trouble with hulls is rounding: a point seems to be outside of one
//! triangle but not of its neighbour. The points of meshes have 24 bits, which
//! leaves enough room to calculate the side of a point without rounding.

use std::collections::HashMap;

use rustaerial_math::Vec3;

type Vector = Vec3<f64>;

/// Below this part of the size, points are in one place, line or plane.
/// MuJoCo's `mjMINVAL`.
const FLAT: f64 = 1e-15;

struct Face {
    /// Against the clock as seen from outside.
    corners: [u32; 3],
    corner: Vector,
    /// Points to the outside. Its length is twice the area.
    normal: Vector,
    /// The points outside this face that are not in the hull yet, and the one that
    /// is farthest away.
    outside: Vec<u32>,
    farthest: Option<(f64, u32)>,
    is_gone: bool,
}

impl Face {
    fn new(points: &[Vector], corners: [u32; 3]) -> Self {
        let [a, b, c] = corners.map(|corner| points[corner as usize]);
        // Differences have up to 25 bits and their products 50, so nothing is lost
        // unless the coordinates of one point differ by a factor of a billion.
        let normal = (b - a).cross(c - a);
        Self { corners, corner: a, normal, outside: Vec::new(), farthest: None, is_gone: false }
    }

    /// Whether the corners are on one line, so that no side is the outside. Such
    /// faces close the surface where a point is on the line of an edge.
    fn is_line(&self) -> bool {
        self.normal == Vector::ZERO
    }

    /// Above zero for points outside, and grows with the distance.
    fn height(&self, point: Vector) -> f64 {
        dot(self.normal, point - self.corner)
    }

    fn edges(&self) -> [(u32, u32); 3] {
        let [a, b, c] = self.corners;
        [(a, b), (b, c), (c, a)]
    }

    /// Takes a point if it is outside.
    fn take(&mut self, points: &[Vector], point: u32) -> bool {
        let height = self.height(points[point as usize]);
        if height <= 0.0 {
            return false;
        }
        if self.farthest.is_none_or(|(most, _)| height > most) {
            self.farthest = Some((height, point));
        }
        self.outside.push(point);
        true
    }
}

/// The scalar product, with a sign that is right even if its parts almost cancel.
fn dot(a: Vector, b: Vector) -> f64 {
    let products = [a.x * b.x, a.y * b.y, a.z * b.z];
    let [x, y, z] = products;
    let plain = x + y + z;
    // Four roundings of 1.1e-16 each.
    if plain.abs() > 1e-15 * (x.abs() + y.abs() + z.abs()) {
        return plain;
    }
    let lost = |a: f64, b: f64, product: f64| a.mul_add(b, -product);
    let losses = lost(a.x, b.x, x) + lost(a.y, b.y, y) + lost(a.z, b.z, z);
    // The sum of two numbers, and what rounding took from it.
    let add = |a: f64, b: f64| {
        let sum = a + b;
        let part = sum - a;
        (sum, (a - (sum - part)) + (b - part))
    };
    let (sum, first) = add(x, y);
    let (sum, second) = add(sum, z);
    sum + (first + second + losses)
}

/// The triangles of the smallest convex surface around `points`, against the clock
/// as seen from outside. Each corner is the number of a point.
///
/// The points should have no more than 24 significant bits, as in files of meshes.
/// Otherwise rounding can put a point on the wrong side of a triangle.
///
/// # Errors
///
/// When the points have no hull with an inside. The text completes the sentence "the
/// vertices ...".
pub fn convex_hull(points: &[Vector]) -> Result<Vec<[u32; 3]>, &'static str> {
    let first = first_four(points)?;
    let [a, b, c, d] = first;
    let mut faces: Vec<Face> = [[a, b, c], [a, c, d], [a, d, b], [b, d, c]]
        .into_iter()
        .map(|corners| Face::new(points, corners))
        .collect();
    // The face at the other side of each edge.
    let mut by_edge: HashMap<(u32, u32), usize> = HashMap::new();
    for (index, face) in faces.iter().enumerate() {
        by_edge.extend(face.edges().map(|edge| (edge, index)));
    }
    let all = u32::try_from(points.len()).map_err(|_| "are too many")?;
    for point in (0..all).filter(|point| !first.contains(point)) {
        let _ = faces.iter_mut().any(|face| face.take(points, point));
    }

    let mut waiting: Vec<usize> = (0..faces.len()).collect();
    while let Some(index) = waiting.pop() {
        let Some((_, top)) = faces[index].farthest.filter(|_| !faces[index].is_gone) else {
            continue;
        };
        // The faces that the point sees are connected.
        let mut seen = vec![index];
        let mut border = Vec::new();
        faces[index].is_gone = true;
        let mut next = 0;
        while let Some(&face) = seen.get(next) {
            next += 1;
            for (from, to) in faces[face].edges() {
                let Some(&other) = by_edge.get(&(to, from)) else { continue };
                if faces[other].is_gone {
                    continue;
                }
                if faces[other].is_line() || faces[other].height(points[top as usize]) > 0.0 {
                    faces[other].is_gone = true;
                    seen.push(other);
                } else {
                    border.push((from, to));
                }
            }
        }
        // An edge of the border may have been followed before the face behind it
        // was found to be visible.
        border.retain(|&(from, to)| by_edge.get(&(to, from)).is_some_and(|&f| !faces[f].is_gone));

        let mut left: Vec<u32> = Vec::new();
        for face in seen {
            left.append(&mut faces[face].outside);
            for edge in faces[face].edges() {
                by_edge.remove(&edge);
            }
        }
        let start = faces.len();
        for (from, to) in border {
            let face = Face::new(points, [from, to, top]);
            by_edge.extend(face.edges().map(|edge| (edge, faces.len())));
            waiting.push(faces.len());
            faces.push(face);
        }
        for point in left.into_iter().filter(|&point| point != top) {
            let _ = faces[start..].iter_mut().any(|face| face.take(points, point));
        }
    }
    Ok(faces.into_iter().filter(|face| !face.is_gone).map(|face| face.corners).collect())
}

/// Four points that are not in one plane, so that the first three are against the
/// clock as seen from outside. Far apart, so that rounding matters little.
fn first_four(points: &[Vector]) -> Result<[u32; 4], &'static str> {
    let farthest = |distance: &dyn Fn(Vector) -> f64| {
        let mut most = (0.0, 0);
        for (index, &point) in (0_u32..).zip(points) {
            let distance = distance(point);
            if distance > most.0 {
                most = (distance, index);
            }
        }
        most
    };
    let a = *points.first().ok_or("are missing")?;
    let (length, second) = farthest(&|point| (point - a).norm());
    if length <= FLAT {
        return Err("are all in one place, so they have no hull");
    }
    let along = (points[second as usize] - a) * (1.0 / length);
    let (width, third) = farthest(&|point| (point - a).cross(along).norm());
    if width <= FLAT * length {
        return Err("are all on one line, so they have no hull");
    }
    let normal = along.cross(points[third as usize] - a) * (1.0 / width);
    let (height, fourth) = farthest(&|point| (point - a).dot(normal).abs());
    if height <= FLAT * length {
        return Err("are all in one plane, so they have no hull");
    }
    let is_above = (points[fourth as usize] - a).dot(normal) > 0.0;
    Ok(if is_above { [0, third, second, fourth] } else { [0, second, third, fourth] })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn volume(points: &[Vector], faces: &[[u32; 3]]) -> f64 {
        let corner = |index: u32| points[index as usize];
        let six = |&[a, b, c]: &[u32; 3]| corner(a).dot(corner(b).cross(corner(c)));
        faces.iter().map(six).sum::<f64>() / 6.0
    }

    /// Every edge must have exactly one neighbour.
    fn is_closed(faces: &[[u32; 3]]) -> bool {
        let edges = faces.iter().flat_map(|&[a, b, c]| [(a, b), (b, c), (c, a)]);
        let mut count: HashMap<_, i32> = HashMap::new();
        edges.for_each(|edge| *count.entry(edge).or_default() += 1);
        count.iter().all(|(&(a, b), &n)| n == 1 && count.contains_key(&(b, a)))
    }

    #[test]
    fn a_cube_of_points_has_the_volume_of_the_cube() {
        let mut points = Vec::new();
        for index in 0..1000_i32 {
            let digit = |place: i32| f64::from(index / place % 10) / 9.0;
            points.push(Vector::new(digit(1), 2.0 * digit(10), 3.0 * digit(100)));
        }
        let faces = convex_hull(&points).unwrap();
        assert!((volume(&points, &faces) - 6.0).abs() < 1e-12);
        assert!(is_closed(&faces));
    }

    /// Points on a sphere in no order, so that all of them are corners.
    #[test]
    fn all_points_of_a_sphere_are_corners() {
        let mut points = Vec::new();
        for index in 0..2000_i32 {
            let z = 1.0 - (2.0 * f64::from(index) + 1.0) / 2000.0;
            let angle = 2.4 * f64::from(index);
            let radius = (1.0 - z * z).sqrt();
            // Rounded as in a file.
            let round = |value: f64| (value * 1e6).round() / 1e6;
            let (x, y) = (radius * angle.cos(), radius * angle.sin());
            points.push(Vector::new(round(x), round(y), round(z)));
        }
        let faces = convex_hull(&points).unwrap();
        assert_eq!(faces.len(), 2 * 2000 - 4);
        assert!(is_closed(&faces));
        assert!((volume(&points, &faces) - 4.18879).abs() < 0.02);
    }

    #[test]
    fn flat_points_have_no_hull() {
        let point = |x: f64, y: f64| Vector::new(x, y, 1.0 + x);
        assert!(convex_hull(&[point(1.0, 1.0); 5]).unwrap_err().contains("place"));
        let line: Vec<_> = (0..5).map(|i| point(f64::from(i), f64::from(2 * i))).collect();
        assert!(convex_hull(&line).unwrap_err().contains("line"));
        let plane: Vec<_> = (0..9).map(|i| point(f64::from(i % 3), f64::from(i / 3))).collect();
        assert!(convex_hull(&plane).unwrap_err().contains("plane"));
    }
}
