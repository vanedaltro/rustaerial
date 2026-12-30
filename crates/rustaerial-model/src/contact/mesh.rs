//! Shapes that need more numbers than a size.

use std::collections::{HashMap, HashSet};
use std::ops;

use rustaerial_math::{Real, Vec3};

use super::convex_hull;
use crate::Model;

/// A convex shape: the smallest around some points.
#[derive(Clone, Debug, PartialEq)]
pub struct ConvexMesh {
    vertices: Vec<Vec3<f64>>,
    triangles: Vec<[u32; 3]>,
    faces: Vec<Flat>,
}

/// Triangles in nearly one plane that hang together: the normal of the plane, and the
/// corners around them.
#[derive(Clone, Debug, PartialEq)]
struct Flat {
    normal: Vec3<f64>,
    corners: Vec<u32>,
}

impl ConvexMesh {
    /// The smallest convex shape around these points, for example the vertices of a
    /// mesh. Points inside it are left out.
    ///
    /// # Errors
    ///
    /// When a point is not finite, or the points are fewer than four or all in one plane.
    /// The text completes the sentence "the vertices ...".
    pub fn new(points: &[Vec3<f32>]) -> Result<Self, &'static str> {
        let points: Vec<Vec3<f64>> = points.iter().map(|point| point.cast()).collect();
        if !points.iter().all(|point| point.is_finite()) {
            return Err("must be finite");
        }
        let mut triangles = convex_hull(&points)?;
        // The number of each point that is a corner, in the order of the points.
        let mut numbers = vec![None; points.len()];
        for corner in triangles.iter().flatten() {
            numbers[*corner as usize] = Some(0);
        }
        let mut vertices = Vec::new();
        for (number, point) in numbers.iter_mut().zip(points) {
            if let Some(number) = number {
                // Fits, because the hull counts all points in 32 bits.
                *number = u32::try_from(vertices.len()).map_err(|_| "are too many")?;
                vertices.push(point);
            }
        }
        for corner in triangles.iter_mut().flatten() {
            *corner = numbers[*corner as usize].unwrap_or_default();
        }
        let faces = flat_faces(&vertices, &triangles);
        Ok(Self { vertices, triangles, faces })
    }

    /// The corners.
    #[must_use]
    pub fn vertices(&self) -> &[Vec3<f64>] {
        &self.vertices
    }

    /// The surface: three corners for each triangle, against the clock as seen from
    /// outside.
    #[must_use]
    pub fn triangles(&self) -> &[[u32; 3]] {
        &self.triangles
    }
}

/// A convex mesh in a compiled model.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConvexPart {
    /// Its part of [`Model::mesh_vertices`].
    pub vertices: ops::Range<usize>,
    /// Its part of [`Model::mesh_triangles`]. The corners count from its first vertex.
    pub triangles: ops::Range<usize>,
    /// Its part of [`Model::mesh_faces`].
    pub faces: ops::Range<usize>,
}

/// A flat face of a convex mesh, of one or more triangles. Two bodies that touch with such
/// faces do so at several points.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshFace<T> {
    /// Points to the outside. Length one.
    pub normal: Vec3<T>,
    /// Its part of [`Model::mesh_corners`]: at least three corners, against the clock as
    /// seen from outside. They count from the first vertex of the mesh.
    pub corners: ops::Range<usize>,
}

/// Puts neighbouring triangles together that are less than about 0.3 degrees apart. The
/// corners of a file are rounded, so that no four of them are exactly in one plane.
///
/// MuJoCo does this too, with triangles whose angles are the same after rounding to 0.01.
fn flat_faces(vertices: &[Vec3<f64>], triangles: &[[u32; 3]]) -> Vec<Flat> {
    let sides = |[a, b, c]: [u32; 3]| [(a, b), (b, c), (c, a)];
    // Twice the area of each, along its normal.
    let area = |triangle: usize| {
        let [a, b, c] = triangles[triangle].map(|corner| vertices[corner as usize]);
        (b - a).cross(c - a)
    };
    let unit = |v: Vec3<f64>| v * (1.0 / v.norm());
    let mut by_side = HashMap::new();
    for (index, &triangle) in triangles.iter().enumerate() {
        by_side.extend(sides(triangle).map(|side| (side, index)));
    }
    let mut largest_first: Vec<usize> = (0..triangles.len()).collect();
    let square = |triangle: usize| area(triangle).dot(area(triangle));
    largest_first.sort_by(|&a, &b| square(b).total_cmp(&square(a)).then(a.cmp(&b)));

    let mut faces = Vec::new();
    let mut is_used = vec![false; triangles.len()];
    for start in largest_first {
        // One without an area has no normal. What is around it closes the surface.
        if is_used[start] || square(start) == 0.0 {
            continue;
        }
        is_used[start] = true;
        let normal = unit(area(start));
        let mut group = vec![start];
        let mut next = 0;
        while let Some(&triangle) = group.get(next) {
            next += 1;
            for (from, to) in sides(triangles[triangle]) {
                let Some(&other) = by_side.get(&(to, from)) else { continue };
                let along = area(other);
                if !is_used[other] && along.dot(normal) >= (1.0 - 1.25e-5) * along.norm() {
                    is_used[other] = true;
                    group.push(other);
                }
            }
        }
        let sum = group.iter().fold(Vec3::ZERO, |sum, &triangle| sum + area(triangle));
        if let Some(corners) = outline(&group, triangles) {
            faces.push(Flat { normal: unit(sum), corners });
        } else {
            // Rounding made a hole or a loop. Then each triangle is a face.
            faces.extend(group.into_iter().filter(|&one| square(one) > 0.0).map(|triangle| Flat {
                normal: unit(area(triangle)),
                corners: triangles[triangle].to_vec(),
            }));
        }
    }
    faces
}

/// The corners around some triangles, or none if that is not one closed line.
fn outline(group: &[usize], triangles: &[[u32; 3]]) -> Option<Vec<u32>> {
    let mut border = HashSet::new();
    for &triangle in group {
        let [a, b, c] = triangles[triangle];
        for (from, to) in [(a, b), (b, c), (c, a)] {
            if !border.remove(&(to, from)) {
                border.insert((from, to));
            }
        }
    }
    let count = border.len();
    let following: HashMap<u32, u32> = border.into_iter().collect();
    let first = *following.keys().min()?;
    let mut corners = vec![first];
    while corners.len() <= count {
        let next = *following.get(corners.last()?)?;
        if next == first {
            break;
        }
        corners.push(next);
    }
    (corners.len() == count && following.len() == count).then_some(corners)
}

pub(crate) fn compile_mesh<T: Real>(model: &mut Model<T>, mesh: &ConvexMesh) {
    let (vertices, triangles) = (model.mesh_vertices.len(), model.mesh_triangles.len());
    model.mesh_vertices.extend(mesh.vertices.iter().map(|vertex| vertex.cast::<T>()));
    model.mesh_triangles.extend(&mesh.triangles);
    let faces = model.mesh_faces.len();
    for face in &mesh.faces {
        let corners = model.mesh_corners.len();
        model.mesh_corners.extend(&face.corners);
        let corners = corners..model.mesh_corners.len();
        model.mesh_faces.push(MeshFace { normal: face.normal.cast(), corners });
    }
    model.meshes.push(ConvexPart {
        vertices: vertices..model.mesh_vertices.len(),
        triangles: triangles..model.mesh_triangles.len(),
        faces: faces..model.mesh_faces.len(),
    });
}

/// The description of terrain: heights on a grid, with straight lines between them.
/// Below them it is solid down to `depth` under z = 0.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HeightFieldSpec {
    /// The number of rows, along y. At least 2.
    pub rows: usize,
    /// The number of columns, along x. At least 2.
    pub columns: usize,
    /// Half its lengths along x and y, in metres.
    pub half_lengths: [f64; 2],
    /// How far it goes down below z = 0, in metres. Above zero.
    pub depth: f64,
    /// The heights in metres, none below zero. Row by row, beginning with that at the
    /// smallest y, and each beginning at the smallest x.
    pub heights: Vec<f64>,
}

/// Terrain in a compiled model, see [`HeightFieldSpec`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeightField<T> {
    /// The number of rows, along y.
    pub rows: usize,
    /// The number of columns, along x.
    pub columns: usize,
    /// Half its lengths along x and y.
    pub half_lengths: [T; 2],
    /// How far it goes down below z = 0.
    pub depth: T,
    /// Where its heights begin in [`Model::heights`]. That of a row and column is
    /// `row * columns + column` after it.
    pub first: usize,
}

pub(crate) fn compile_field<T: Real>(model: &mut Model<T>, field: &HeightFieldSpec) {
    model.height_fields.push(HeightField {
        rows: field.rows,
        columns: field.columns,
        half_lengths: field.half_lengths.map(T::from_f64),
        depth: T::from_f64(field.depth),
        first: model.heights.len(),
    });
    model.heights.extend(field.heights.iter().map(|&height| T::from_f64(height)));
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The corners of a prism with a top of this many, rounded as in a file.
    fn prism(corners: u16) -> ConvexMesh {
        let points = (0..2 * corners).map(|index| {
            let angle = std::f32::consts::TAU * f32::from(index / 2) / f32::from(corners);
            let round = |value: f32| (value * 1e5).round() / 1e5;
            Vec3::new(round(angle.cos()), round(angle.sin()), f32::from(index % 2))
        });
        ConvexMesh::new(&points.collect::<Vec<_>>()).unwrap()
    }

    #[test]
    fn triangles_in_one_plane_are_one_face() {
        for count in [3, 4, 7, 40] {
            let mesh = prism(count);
            let mut sizes: Vec<_> = mesh.faces.iter().map(|face| face.corners.len()).collect();
            sizes.sort_unstable();
            let mut expected = vec![4; usize::from(count)];
            expected.extend([usize::from(count); 2]);
            expected.sort_unstable();
            assert_eq!(sizes, expected);

            for Flat { normal, corners } in &mesh.faces {
                let corner = |i: usize| mesh.vertices[corners[i % corners.len()] as usize];
                assert!((normal.norm() - 1.0).abs() < 1e-14);
                for index in 0..corners.len() {
                    // Against the clock as seen from outside, with the rest behind it.
                    let (a, b, c) = (corner(index), corner(index + 1), corner(index + 2));
                    assert!((b - a).cross(c - b).dot(*normal) > 0.0);
                    let highest = mesh.vertices.iter().map(|&v| normal.dot(v - a));
                    assert!(highest.fold(0.0, f64::max) < 1e-4);
                }
            }
        }
    }

    #[test]
    fn the_faces_of_a_round_mesh_close_it() {
        let points: Vec<_> = (0..200_u16)
            .map(|index| {
                let z = 1.0 - (2.0 * f32::from(index) + 1.0) / 200.0;
                let (sin, cos) = (2.4 * f32::from(index)).sin_cos();
                let radius = (1.0 - z * z).sqrt();
                Vec3::new(radius * cos, radius * sin, z)
            })
            .collect();
        let mesh = ConvexMesh::new(&points).unwrap();
        let sides: usize = mesh.faces.iter().map(|face| face.corners.len()).sum();
        // Euler's formula, with two faces at each edge.
        assert_eq!(mesh.vertices.len() + mesh.faces.len(), sides / 2 + 2);
    }
}
