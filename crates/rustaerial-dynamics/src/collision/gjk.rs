//! The shortest way between two convex shapes.
//!
//! All differences between a point of the first shape and one of the second make a
//! convex shape too. The distance of that from zero is the distance of the two shapes.
//! The method comes near to it with a simplex, a point, line, triangle or tetrahedron of
//! such differences: again and again it takes the point of the simplex that is nearest
//! to zero, and adds the difference that is the farthest from there towards zero.
//!
//! E. G. Gilbert, D. W. Johnson, S. S. Keerthi, "A fast procedure for computing the
//! distance between complex objects in three-dimensional space", *IEEE Journal on
//! Robotics and Automation* 4 (2), 1988.

use rustaerial_math::{Real, Vec3};

use super::convex::{Core, Effort};

/// A point of the first shape, and how far it is from one of the second.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Vertex<T> {
    pub first: Vec3<T>,
    pub difference: Vec3<T>,
}

impl<T: Real> Vertex<T> {
    /// The difference that is the farthest in a direction of length one.
    pub fn support(first: &Core<'_, T>, second: &Core<'_, T>, direction: Vec3<T>) -> Self {
        let point = first.support(direction);
        Self { first: point, difference: point - second.support(-direction) }
    }
}

/// Up to four vertices.
#[derive(Clone, Copy, Debug)]
pub(super) struct Simplex<T> {
    list: [Vertex<T>; 4],
    count: usize,
}

impl<T: Real> Simplex<T> {
    pub fn vertices(&self) -> &[Vertex<T>] {
        &self.list[..self.count]
    }

    /// The mean of the vertices with these weights.
    pub fn at(&self, weights: [T; 4]) -> Vertex<T> {
        let mut sum = Vertex { first: Vec3::ZERO, difference: Vec3::ZERO };
        for (vertex, weight) in self.vertices().iter().zip(weights) {
            sum.first += vertex.first * weight;
            sum.difference += vertex.difference * weight;
        }
        sum
    }
}

/// The result of [`nearest`].
pub(super) struct Nearest<T> {
    pub simplex: Simplex<T>,
    /// Of the vertices of the simplex.
    pub weights: [T; 4],
    /// From the point of the second shape to that of the first. Zero if they overlap.
    pub between: Vec3<T>,
}

/// The nearest points, or none if the shapes are farther apart than `limit`. If they
/// overlap, the simplex has zero inside or nearly so.
pub(super) fn nearest<T: Real>(
    first: &Core<'_, T>,
    second: &Core<'_, T>,
    limit: T,
    effort: Effort<T>,
) -> Option<Nearest<T>> {
    // The way from here to the shape of differences is at least this long.
    let is_too_far = |towards: Vec3<T>, vertex: &Vertex<T>| towards.dot(vertex.difference) < -limit;
    let middle = second.center() - first.center();
    let length = middle.norm();
    let start = if length > T::ZERO {
        middle * (T::ONE / length)
    } else {
        Vec3::new(T::ONE, T::ZERO, T::ZERO)
    };
    let vertex = Vertex::support(first, second, start);
    if is_too_far(start, &vertex) {
        return None;
    }
    let mut best = Nearest {
        simplex: Simplex { list: [vertex; 4], count: 1 },
        weights: [T::ONE, T::ZERO, T::ZERO, T::ZERO],
        between: vertex.difference,
    };
    for _ in 0..effort.iterations {
        let distance = best.between.norm();
        if distance <= effort.rounding {
            break;
        }
        let towards = best.between * (-T::ONE / distance);
        let vertex = Vertex::support(first, second, towards);
        if is_too_far(towards, &vertex) {
            return None;
        }
        // The square of what is missing is not more than this.
        let missing = best.between.dot(best.between - vertex.difference);
        let enough = effort.tolerance * effort.tolerance * T::HALF;
        if missing
            <= enough.select_less(distance * effort.rounding, distance * effort.rounding, enough)
        {
            break;
        }
        let mut simplex = best.simplex;
        simplex.list[simplex.count] = vertex;
        simplex.count += 1;
        let Some(closest) = closest(&simplex) else {
            // Zero is inside the tetrahedron.
            best = Nearest { simplex, between: Vec3::ZERO, ..best };
            break;
        };
        // It gets nearer each time, or else rounding is all that is left.
        let is_nearer = closest.point.dot(closest.point) < distance * distance;
        if !is_nearer {
            break;
        }
        best = closest.without_zeros(&simplex);
    }
    Some(best)
}

/// The point of a simplex that is nearest to zero.
#[derive(Clone, Copy)]
pub(super) struct Closest<T> {
    pub point: Vec3<T>,
    pub weights: [T; 4],
}

impl<T: Real> Closest<T> {
    fn or_nearer(self, other: Self) -> Self {
        if other.point.dot(other.point) < self.point.dot(self.point) { other } else { self }
    }

    /// Only the vertices that it needs.
    fn without_zeros(&self, simplex: &Simplex<T>) -> Nearest<T> {
        let mut small = Nearest {
            simplex: Simplex { count: 0, ..*simplex },
            weights: [T::ZERO; 4],
            between: self.point,
        };
        for (vertex, weight) in simplex.vertices().iter().zip(self.weights) {
            if weight > T::ZERO {
                let count = small.simplex.count;
                small.simplex.list[count] = *vertex;
                small.weights[count] = weight;
                small.simplex.count += 1;
            }
        }
        small
    }
}

/// None if zero is inside a tetrahedron.
fn closest<T: Real>(simplex: &Simplex<T>) -> Option<Closest<T>> {
    let points = simplex.list.map(|vertex| vertex.difference);
    match simplex.count {
        // It has at least two.
        0..=2 => Some(of_line(&points, [0, 1])),
        3 => Some(of_triangle(&points, [0, 1, 2])),
        _ => of_tetrahedron(&points),
    }
}

fn of_line<T: Real>(points: &[Vec3<T>; 4], [i, j]: [usize; 2]) -> Closest<T> {
    let (a, along) = (points[i], points[j] - points[i]);
    let square = along.dot(along);
    let part = -a.dot(along);
    let mut weights = [T::ZERO; 4];
    if part <= T::ZERO {
        weights[i] = T::ONE;
        return Closest { point: a, weights };
    }
    if part >= square {
        weights[j] = T::ONE;
        return Closest { point: points[j], weights };
    }
    weights[j] = part / square;
    weights[i] = T::ONE - weights[j];
    // Square to the line, with less rounding than a mean of the ends.
    let nearer = if part < square * T::HALF { a } else { points[j] };
    let point = along.cross(nearer.cross(along)) * (T::ONE / square);
    Closest { point, weights }
}

/// The nearest point of a triangle, by the numbers of its corners.
pub(super) fn of_triangle<T: Real>(points: &[Vec3<T>; 4], [i, j, k]: [usize; 3]) -> Closest<T> {
    let [a, b, c] = [points[i], points[j], points[k]];
    let normal = (b - a).cross(c - a);
    let square = normal.dot(normal);
    // Zero moved into the plane of the triangle.
    let inside = normal * (normal.dot(a) / square);
    let [a, b, c] = [a - inside, b - inside, c - inside];
    let areas = [normal.dot(b.cross(c)), normal.dot(c.cross(a)), normal.dot(a.cross(b))];
    // Not a number, if the corners are on one line. Then the comparisons fail.
    if areas.iter().all(|&area| area > T::ZERO) && inside.is_finite() {
        let mut weights = [T::ZERO; 4];
        let sum = T::ONE / (areas[0] + areas[1] + areas[2]);
        for (index, area) in [i, j, k].into_iter().zip(areas) {
            weights[index] = area * sum;
        }
        return Closest { point: inside, weights };
    }
    // Then it is on a side.
    of_line(points, [i, j]).or_nearer(of_line(points, [j, k])).or_nearer(of_line(points, [k, i]))
}

fn of_tetrahedron<T: Real>(points: &[Vec3<T>; 4]) -> Option<Closest<T>> {
    let mut best: Option<Closest<T>> = None;
    for [i, j, k, opposite] in [[0, 1, 2, 3], [0, 1, 3, 2], [0, 2, 3, 1], [1, 2, 3, 0]] {
        let a = points[i];
        let normal = (points[j] - a).cross(points[k] - a);
        let (zero, other) = (-normal.dot(a), normal.dot(points[opposite] - a));
        // If zero and the fourth corner are on the same side, another face is nearer.
        if zero * other > T::ZERO {
            continue;
        }
        let face = of_triangle(points, [i, j, k]);
        best = Some(best.map_or(face, |best| best.or_nearer(face)));
    }
    best
}
