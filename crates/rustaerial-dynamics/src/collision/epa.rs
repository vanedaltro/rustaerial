//! The shortest way out for two convex shapes that overlap.
//!
//! As in [`gjk`] this is about the shape of all differences between points
//! of the two. Zero is inside it now, and the nearest place of its surface says how to
//! separate them. A polyhedron inside that shape grows until its nearest face is on the
//! surface.
//!
//! G. van den Bergen, "Proximity queries and penetration depth computation on 3D game
//! objects", *Game Developers Conference*, 2001. Two things are different here. The
//! polyhedron does not need zero inside at the start, because distances of its faces
//! have a sign: the face with the smallest one is the next, and then zero gets inside by
//! itself. And every direction that was ever tried is a way out of a known length, so
//! that there is always a valid answer, however bad the rounding is.

use rustaerial_math::{Real, Vec3};

use super::convex::{Core, Effort};
use super::gjk::{self, Simplex, Vertex};

/// More are never done, whatever the options say, because the memory is made for this.
pub(super) const MOST_ITERATIONS: usize = 200;
const MOST_VERTICES: usize = MOST_ITERATIONS + 4;
/// A closed surface of triangles has `2 n - 4` of them for `n` corners.
const MOST_FACES: usize = 2 * MOST_VERTICES;

#[derive(Clone, Copy, Debug)]
struct Face<T> {
    /// Against the clock as seen from outside.
    corners: [usize; 3],
    normal: Vec3<T>,
    /// The distance of its plane from zero, along the normal. Infinite for a face
    /// without an area, which has no normal.
    distance: T,
}

/// The polyhedron.
#[derive(Clone, Debug)]
pub(crate) struct Memory<T> {
    vertices: Vec<Vertex<T>>,
    faces: Vec<Face<T>>,
    /// The border of a hole.
    edges: Vec<[usize; 2]>,
}

impl<T: Real> Memory<T> {
    pub fn new() -> Self {
        Self {
            vertices: Vec::with_capacity(MOST_VERTICES),
            faces: Vec::with_capacity(MOST_FACES),
            edges: Vec::with_capacity(MOST_FACES),
        }
    }

    pub fn none() -> Self {
        Self { vertices: Vec::new(), faces: Vec::new(), edges: Vec::new() }
    }

    fn face(&self, corners: [usize; 3]) -> Face<T> {
        let [a, b, c] = corners.map(|corner| self.vertices[corner].difference);
        let normal = (b - a).cross(c - a);
        let length = normal.norm();
        let unit = normal * (T::ONE / length);
        if unit.is_finite() && length > T::ZERO {
            // The mean has less rounding than one corner.
            let distance = unit.dot(a + b + c) * T::from_f64(1.0 / 3.0);
            Face { corners, normal: unit, distance }
        } else {
            Face { corners, normal: Vec3::ZERO, distance: T::from_f64(f64::INFINITY) }
        }
    }

    /// Replaces all faces that a new vertex sees. Returns false if there is no room.
    fn grow(&mut self, vertex: Vertex<T>, rounding: T) -> bool {
        self.edges.clear();
        let (edges, mut has_room) = (&mut self.edges, true);
        self.faces.retain(|face| {
            let is_seen = face.normal.dot(vertex.difference) > face.distance + rounding;
            if is_seen {
                let [a, b, c] = face.corners;
                for [from, to] in [[a, b], [b, c], [c, a]] {
                    // An edge between two faces that are gone is not on the border.
                    if let Some(at) = edges.iter().position(|&edge| edge == [to, from]) {
                        edges.swap_remove(at);
                    } else if edges.len() < MOST_FACES {
                        edges.push([from, to]);
                    } else {
                        has_room = false;
                    }
                }
            }
            !is_seen
        });
        let new = self.vertices.len();
        if !has_room || new == MOST_VERTICES || self.faces.len() + self.edges.len() > MOST_FACES {
            return false;
        }
        self.vertices.push(vertex);
        for index in 0..self.edges.len() {
            let [from, to] = self.edges[index];
            let face = self.face([from, to, new]);
            self.faces.push(face);
        }
        true
    }

    /// The point of each shape at the place of a face that is the nearest to zero.
    ///
    /// Two edges that cross, or a corner and a face, give a flat part of the surface that
    /// consists of several triangles. Only one of them has that place inside.
    fn place(&self, nearest: &Face<T>, rounding: T) -> [Vec3<T>; 2] {
        let is_same_plane = |face: &&Face<T>| {
            let far = |&corner: &usize| {
                let point = self.vertices[corner].difference;
                (nearest.normal.dot(point) - nearest.distance).abs() > rounding
            };
            face.distance.is_finite() && !face.corners.iter().any(far)
        };
        let closest = |face: &Face<T>| {
            let [a, b, c] = face.corners.map(|corner| self.vertices[corner].difference);
            gjk::of_triangle(&[a, b, c, c], [0, 1, 2])
        };
        let mut best = (closest(nearest), nearest);
        for face in self.faces.iter().filter(is_same_plane) {
            let other = closest(face);
            if other.point.dot(other.point) < best.0.point.dot(best.0.point) {
                best = (other, face);
            }
        }
        let mut place = [Vec3::ZERO; 2];
        for (corner, weight) in best.1.corners.into_iter().zip(best.0.weights) {
            let Vertex { first, difference } = self.vertices[corner];
            place[0] += first * weight;
            place[1] += (first - difference) * weight;
        }
        place
    }
}

/// The normal from the first shape to the second, the points of both that are the
/// deepest in the other, and the distance, which is not above zero unless the shapes
/// only seemed to overlap.
type WayOut<T> = (Vec3<T>, [Vec3<T>; 2], T);

/// The shortest way out for two shapes that overlap, or touch within the tolerance.
/// `simplex` is where [`nearest`](super::gjk::nearest) ended.
pub(super) fn way_out<T: Real>(
    first: &Core<'_, T>,
    second: &Core<'_, T>,
    simplex: &Simplex<T>,
    effort: Effort<T>,
    memory: &mut Memory<T>,
) -> WayOut<T> {
    let far = T::from_f64(f64::INFINITY);
    let mut search = Search { first, second, best: (Vec3::ZERO, far, [Vec3::ZERO; 2]) };
    // From one centre to the other is a good guess for round shapes that hardly overlap.
    let between = second.center() - first.center();
    let length = between.norm();
    search.look(if length > effort.rounding {
        between * (T::ONE / length)
    } else {
        Vec3::new(T::ONE, T::ZERO, T::ZERO)
    });
    let is_solid = search.start(simplex, effort.rounding, memory);
    if is_solid {
        for _ in 0..effort.iterations {
            let nearest =
                memory.faces.iter().enumerate().fold(None, |least, (index, face)| match least {
                    Some((_, distance)) if distance <= face.distance => least,
                    _ => Some((index, face.distance)),
                });
            let Some(face) = nearest.map(|(index, _)| memory.faces[index]) else { break };
            if !face.distance.is_finite() {
                break;
            }
            let vertex = Vertex::support(first, second, face.normal);
            let length = face.normal.dot(vertex.difference);
            search.note(face.normal, length, || memory.place(&face, effort.rounding));
            if length <= T::ZERO {
                // They do not overlap.
                break;
            }
            if length - face.distance <= effort.tolerance {
                return (face.normal, memory.place(&face, effort.rounding), -length);
            }
            if !memory.grow(vertex, effort.rounding) {
                break;
            }
        }
    }
    let (normal, length, places) = search.best;
    (normal, places, -length)
}

struct Search<'a, T> {
    first: &'a Core<'a, T>,
    second: &'a Core<'a, T>,
    /// The shortest way out so far: its direction, length, and a point of each shape.
    best: (Vec3<T>, T, [Vec3<T>; 2]),
}

impl<T: Real> Search<'_, T> {
    fn note(&mut self, normal: Vec3<T>, length: T, places: impl FnOnce() -> [Vec3<T>; 2]) {
        if length < self.best.1 {
            self.best = (normal, length, places());
        }
    }

    /// Tries a direction.
    fn look(&mut self, direction: Vec3<T>) -> Vertex<T> {
        let vertex = Vertex::support(self.first, self.second, direction);
        let place = vertex.first;
        self.note(direction, direction.dot(vertex.difference), || {
            [place, place - vertex.difference]
        });
        vertex
    }

    /// Makes a tetrahedron, from the vertices of the simplex as far as they are not in
    /// one plane. Returns false if there is none, because the shapes are flat.
    fn start(&mut self, simplex: &Simplex<T>, rounding: T, memory: &mut Memory<T>) -> bool {
        memory.vertices.clear();
        memory.faces.clear();
        for &vertex in simplex.vertices() {
            if height(&memory.vertices, vertex).abs() > rounding {
                memory.vertices.push(vertex);
            }
        }
        while memory.vertices.len() < 4 {
            let count = memory.vertices.len();
            for direction in outward(&memory.vertices).into_iter().flat_map(|d| [d, -d]) {
                let vertex = self.look(direction);
                if height(&memory.vertices, vertex).abs() > rounding {
                    memory.vertices.push(vertex);
                    break;
                }
            }
            if memory.vertices.len() == count {
                return false;
            }
        }
        let is_above = height(&memory.vertices[..3], memory.vertices[3]) > T::ZERO;
        let faces = if is_above {
            [[0, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]]
        } else {
            [[0, 1, 2], [1, 0, 3], [2, 1, 3], [0, 2, 3]]
        };
        for corners in faces {
            let face = memory.face(corners);
            memory.faces.push(face);
        }
        true
    }
}

/// How far a vertex is from the point, line or plane through up to three others. For a
/// plane it is above zero on the side from which they are against the clock.
fn height<T: Real>(vertices: &[Vertex<T>], vertex: Vertex<T>) -> T {
    let point = |index: usize| vertices[index].difference;
    let far = T::from_f64(f64::INFINITY);
    match vertices.len() {
        0 => far,
        1 => (vertex.difference - point(0)).norm(),
        2 => {
            let along = point(1) - point(0);
            (vertex.difference - point(0)).cross(along).norm() / along.norm()
        }
        _ => {
            let normal = (point(1) - point(0)).cross(point(2) - point(0));
            normal.dot(vertex.difference - point(0)) / normal.norm()
        }
    }
}

/// Directions in which a vertex can be that is not on the point, line or plane through
/// up to three others. The opposite ones are not in the list.
fn outward<T: Real>(vertices: &[Vertex<T>]) -> [Vec3<T>; 3] {
    let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
        .map(|axis| Vec3::from_array(axis.map(T::from_f64)));
    let unit = |v: Vec3<T>| v * (T::ONE / v.norm());
    let point = |index: usize| vertices[index].difference;
    match vertices.len() {
        0 | 1 => axes,
        2 => {
            let along = unit(point(1) - point(0));
            // The axis that is the least along it.
            let [x, y, z] = along.to_array().map(T::abs);
            let axis = if x <= y && x <= z {
                axes[0]
            } else if y <= z {
                axes[1]
            } else {
                axes[2]
            };
            let side = unit(along.cross(axis));
            let other = along.cross(side);
            [side, other, unit(side + other)]
        }
        _ => [unit((point(1) - point(0)).cross(point(2) - point(0))); 3],
    }
}
