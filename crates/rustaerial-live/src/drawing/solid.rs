//! Surfaces with their edges, for drawing lines.

use std::collections::HashMap;
use std::collections::hash_map::Entry;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

use rustaerial_math::Vec3;
use rustaerial_model::HeightFieldSpec;
use rustaerial_model::scene::Mesh;

/// The cosine of the angle between two triangles from which on there is an edge between them.
/// The renderer has the same.
const SMOOTH: f64 = 0.8;
/// How many flat sides a round solid has. More cannot be seen in characters.
const SIDES: u32 = 24;
/// A mesh with more triangles is made coarser: this many steps along its longest side. A
/// terminal has fewer dots than that, unless one looks from very near.
const MOST_TRIANGLES: usize = 60_000;
const STEPS: f64 = 128.0;
/// Terrain with more lines is made coarser too, and only so many are drawn along each side.
const MOST_LINES: usize = 128;
const DRAWN_LINES: usize = 16;

/// The second side of an edge that has only one.
pub const NOTHING: u32 = u32::MAX;

/// A line between two triangles.
#[derive(Clone, Copy, Debug)]
pub struct Edge {
    /// Its two vertices.
    pub ends: [u32; 2],
    /// The triangles beside it. The second can be [`NOTHING`].
    pub sides: [u32; 2],
    /// Whether it is seen from everywhere. A smooth one is seen only where the surface turns
    /// away.
    pub is_sharp: bool,
}

/// A surface of triangles.
#[derive(Clone, Debug, Default)]
pub struct Solid {
    pub vertices: Vec<Vec3<f64>>,
    /// Against the clock as seen from outside.
    pub triangles: Vec<[u32; 3]>,
    /// Which way each triangle looks. Length one.
    pub normals: Vec<Vec3<f64>>,
    pub edges: Vec<Edge>,
    /// The radius of a sphere around the origin that has all of it.
    pub radius: f64,
}

impl Solid {
    /// Finds the edges. What makes no sense is left out.
    fn new(vertices: Vec<Vec3<f64>>, triangles: impl IntoIterator<Item = [u32; 3]>) -> Self {
        let mut solid = Self { vertices, ..Self::default() };
        let far = solid.vertices.iter().map(|vertex| vertex.norm());
        solid.radius = far.filter(|far| far.is_finite()).fold(0.0, f64::max);
        let mut known: HashMap<[u32; 2], usize> = HashMap::new();
        for corners in triangles {
            let [Some(a), Some(b), Some(c)] =
                corners.map(|corner| solid.vertices.get(corner as usize))
            else {
                continue;
            };
            let area = (*b - *a).cross(*c - *a);
            let length = area.norm();
            if !(length > 0.0 && length.is_finite()) {
                continue;
            }
            let normal = area * (1.0 / length);
            let number = index(solid.triangles.len());
            solid.triangles.push(corners);
            solid.normals.push(normal);
            for (from, to) in [(0, 1), (1, 2), (2, 0)] {
                let ends = [corners[from].min(corners[to]), corners[from].max(corners[to])];
                match known.entry(ends) {
                    Entry::Vacant(new) => {
                        new.insert(solid.edges.len());
                        solid.edges.push(Edge { ends, sides: [number, NOTHING], is_sharp: true });
                    }
                    Entry::Occupied(edge) => {
                        let edge = &mut solid.edges[*edge.get()];
                        // Where more than two meet, the first two decide.
                        if edge.sides[1] == NOTHING {
                            edge.sides[1] = number;
                            let other = solid.normals[edge.sides[0] as usize];
                            edge.is_sharp = other.dot(normal) < SMOOTH;
                        }
                    }
                }
            }
        }
        solid
    }

    pub fn cube(half: Vec3<f64>) -> Self {
        let corner = |bit: u32| {
            let side = |place: u32, half: f64| if bit >> place & 1 == 1 { half } else { -half };
            Vec3::new(side(0, half.x), side(1, half.y), side(2, half.z))
        };
        let faces =
            [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
        Self::new((0..8).map(corner).collect(), faces.into_iter().flat_map(halves))
    }

    pub fn ball(size: Vec3<f64>) -> Self {
        Self::round(size, 0.0)
    }

    pub fn capsule(radius: f64, half_length: f64) -> Self {
        Self::round(Vec3::splat(radius), half_length)
    }

    /// A ball whose halves are moved apart along z.
    fn round(size: Vec3<f64>, apart: f64) -> Self {
        let steps = SIDES / 4;
        // A ball has only one ring around its middle.
        let rings = (0..=2 * steps + 1).filter(|ring| apart > 0.0 || *ring != steps + 1);
        let rings = rings.map(|ring| {
            let is_upper = ring > steps;
            let step = f64::from(ring - u32::from(is_upper));
            let angle = PI * step / f64::from(2 * steps) - FRAC_PI_2;
            let (up, out) = angle.sin_cos();
            // At the poles all corners are the same one.
            let out = if ring == 0 || ring == 2 * steps + 1 { 0.0 } else { out };
            (up * size.z + if is_upper { apart } else { -apart }, out)
        });
        Self::rings(size, rings)
    }

    pub fn cylinder(radius: f64, half_length: f64) -> Self {
        let rings =
            [(-half_length, 0.0), (-half_length, 1.0), (half_length, 1.0), (half_length, 0.0)];
        Self::rings(Vec3::splat(radius), rings)
    }

    /// Rings around z, from below to above, each with its height and its share of the size.
    /// One without a size is a point.
    fn rings(size: Vec3<f64>, rings: impl IntoIterator<Item = (f64, f64)>) -> Self {
        let mut vertices = Vec::new();
        let mut triangles = Vec::new();
        let mut last: Option<Vec<u32>> = None;
        for (height, share) in rings {
            let first = index(vertices.len());
            let count = if share == 0.0 { 1 } else { SIDES };
            vertices.extend((0..count).map(|side| {
                let (sin, cos) = (TAU * f64::from(side) / f64::from(SIDES)).sin_cos();
                Vec3::new(size.x * share * cos, size.y * share * sin, height)
            }));
            let ring: Vec<u32> = (0..SIDES).map(|side| first + side % count).collect();
            if let Some(last) = last.replace(ring.clone()) {
                for side in 0..ring.len() {
                    let next = (side + 1) % ring.len();
                    triangles.extend(halves([last[side], last[next], ring[next], ring[side]]));
                }
            }
        }
        Self::new(vertices, triangles)
    }

    pub fn mesh(mesh: &Mesh) -> Self {
        let wide = |vertex: &Vec3<f32>| Vec3::from_array(vertex.to_array().map(f64::from));
        let vertices: Vec<_> = mesh.vertices.iter().map(wide).collect();
        let step = (mesh.triangles.len() > MOST_TRIANGLES).then(|| longest(&vertices) / STEPS);
        let (vertices, triangles) = joined(&vertices, &mesh.triangles, step.unwrap_or(0.0));
        Self::new(vertices, triangles)
    }

    /// The top of terrain, with a grid of lines on it, and its walls.
    pub fn terrain(grid: &HeightFieldSpec) -> Self {
        let coarser = |count: usize| {
            let step = count.saturating_sub(1).div_ceil(MOST_LINES).max(1);
            let mut lines: Vec<usize> = (0..count).step_by(step).collect();
            if count > 0 && lines.last() != Some(&(count - 1)) {
                lines.push(count - 1);
            }
            lines
        };
        #[allow(clippy::cast_precision_loss, reason = "a grid is not that large")]
        let along = |line: usize, count: usize, half: f64| {
            half * (2.0 * line as f64 / count.saturating_sub(1).max(1) as f64 - 1.0)
        };
        let (rows, columns) = (coarser(grid.rows), coarser(grid.columns));
        let mut vertices: Vec<_> = rows
            .iter()
            .flat_map(|&row| {
                columns.iter().map(move |&column| {
                    let height = grid.heights.get(row * grid.columns + column).copied();
                    let x = along(column, grid.columns, grid.half_lengths[0]);
                    let y = along(row, grid.rows, grid.half_lengths[1]);
                    Vec3::new(x, y, height.unwrap_or(0.0))
                })
            })
            .collect();
        let (height, width) = (rows.len(), columns.len());
        let at = |row: usize, column: usize| index(row * width + column);
        let squares = (1..rows.len()).flat_map(|row| (1..width).map(move |column| (row, column)));
        let mut triangles: Vec<_> = squares
            .flat_map(|(row, column)| {
                // The same halves as those that things touch.
                let (low, high) = (at(row - 1, column - 1), at(row, column));
                [[at(row, column - 1), low, high], [low, at(row - 1, column), high]]
            })
            .collect();
        let top = [vertices.len(), triangles.len()].map(index);
        if height > 1 && width > 1 {
            // Around the border, against the clock from above.
            let border = (0..width - 1)
                .map(|column| at(0, column))
                .chain((0..height - 1).map(|row| at(row, width - 1)))
                .chain((1..width).rev().map(|column| at(height - 1, column)))
                .chain((1..height).rev().map(|row| at(row, 0)));
            let border: Vec<u32> = border.collect();
            for (number, corner) in border.iter().enumerate() {
                let next = (number + 1) % border.len();
                let [low, next_low] = [number, next].map(|number| top[0] + index(number));
                vertices.push(Vec3 { z: -grid.depth, ..vertices[*corner as usize] });
                triangles.extend(halves([low, next_low, border[next], *corner]));
            }
        }
        let mut solid = Self::new(vertices, triangles);
        let steps = [height, width].map(|count| count.div_ceil(DRAWN_LINES).max(1));
        for edge in &mut solid.edges {
            if edge.ends[1] >= top[0] || edge.sides[1] >= top[1] {
                // Of the walls, only their borders are sharp.
                continue;
            }
            let [a, b] = edge.ends.map(|end| [end as usize / width, end as usize % width]);
            let is_on = |axis: usize| a[axis] == b[axis] && a[axis].is_multiple_of(steps[axis]);
            edge.is_sharp = is_on(0) || is_on(1);
        }
        solid
    }
}

fn index(number: usize) -> u32 {
    // Nobody has the memory for more, and `new` leaves out corners that are not there.
    u32::try_from(number).unwrap_or(NOTHING)
}

/// The two triangles of a square.
fn halves([a, b, c, d]: [u32; 4]) -> [[u32; 3]; 2] {
    [[a, b, c], [a, c, d]]
}

/// The longest side of a box around all.
fn longest(vertices: &[Vec3<f64>]) -> f64 {
    let sides = (0..3).map(|axis| {
        let numbers = vertices.iter().map(|vertex| vertex.to_array()[axis]);
        let ends =
            numbers.fold([f64::INFINITY, f64::NEG_INFINITY], |[a, b], it| [a.min(it), b.max(it)]);
        ends[1] - ends[0]
    });
    sides.fold(0.0, f64::max)
}

/// Makes one vertex of all in the same cube with sides of `step`, or of those in the same place
/// if it is zero. Files often have three of their own for each triangle, which would then have
/// no neighbours.
fn joined(
    vertices: &[Vec3<f64>],
    triangles: &[[u32; 3]],
    step: f64,
) -> (Vec<Vec3<f64>>, Vec<[u32; 3]>) {
    let mut known: HashMap<[u64; 3], u32> = HashMap::new();
    let mut sums: Vec<(Vec3<f64>, f64)> = Vec::new();
    let new: Vec<u32> = vertices
        .iter()
        .map(|vertex| {
            // Adding zero makes one zero of both.
            let key = vertex.to_array().map(|part| {
                (if step > 0.0 { (part / step).floor() } else { part } + 0.0).to_bits()
            });
            let number = *known.entry(key).or_insert_with(|| {
                sums.push((Vec3::ZERO, 0.0));
                index(sums.len() - 1)
            });
            let sum = &mut sums[number as usize];
            *sum = (sum.0 + *vertex, sum.1 + 1.0);
            number
        })
        .collect();
    let vertices = sums.into_iter().map(|(sum, count)| sum * (1.0 / count)).collect();
    let corner = |corner: &u32| new.get(*corner as usize).copied();
    let triangles = triangles.iter().filter_map(|[a, b, c]| {
        let corners = [corner(a)?, corner(b)?, corner(c)?];
        let is_flat =
            corners[0] == corners[1] || corners[1] == corners[2] || corners[2] == corners[0];
        (!is_flat).then_some(corners)
    });
    (vertices, triangles.collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every edge has two sides, and all triangles look outwards.
    fn check_closed(solid: &Solid) {
        assert!(solid.edges.iter().all(|edge| edge.sides[1] != NOTHING));
        for (corners, normal) in solid.triangles.iter().zip(&solid.normals) {
            assert!(solid.vertices[corners[0] as usize].dot(*normal) > 0.0);
        }
    }

    fn sharp(solid: &Solid) -> usize {
        solid.edges.iter().filter(|edge| edge.is_sharp).count()
    }

    #[test]
    fn solids_are_closed_and_have_their_edges() {
        let size = Vec3::new(1.0, 2.0, 3.0);
        let solids = [
            (Solid::cube(size), 12),
            (Solid::ball(size), 0),
            (Solid::capsule(0.5, 2.0), 0),
            (Solid::cylinder(0.5, 2.0), 48),
        ];
        for (solid, edges) in solids {
            check_closed(&solid);
            assert_eq!(sharp(&solid), edges);
        }
        assert_eq!(Solid::capsule(0.5, 2.0).radius, 2.5);
    }

    fn mesh(solid: &Solid) -> Mesh {
        // Three vertices for each triangle, as in an STL file.
        let corners = solid.triangles.iter().flatten();
        #[allow(clippy::cast_possible_truncation, reason = "as in files")]
        let narrow = |corner: &u32| {
            Vec3::from_array(solid.vertices[*corner as usize].to_array().map(|part| part as f32))
        };
        let triangles =
            (0..index(solid.triangles.len())).map(|it| [3 * it, 3 * it + 1, 3 * it + 2]);
        Mesh {
            vertices: corners.map(narrow).collect(),
            triangles: triangles.collect(),
            ..Mesh::default()
        }
    }

    #[test]
    fn a_mesh_has_only_its_important_edges() {
        let solid = Solid::mesh(&mesh(&Solid::cube(Vec3::splat(0.1))));
        assert_eq!((solid.vertices.len(), solid.edges.len(), sharp(&solid)), (8, 18, 12));
        check_closed(&solid);
        let mut broken = mesh(&Solid::cube(Vec3::splat(0.1)));
        broken.triangles.extend([[0, 0, 1], [7, 8, 5000]]);
        broken.vertices.push(Vec3::splat(f32::NAN));
        broken.triangles.push([0, 1, 36]);
        assert_eq!(Solid::mesh(&broken).triangles.len(), 12);
    }

    #[test]
    fn detailed_meshes_and_terrain_are_made_coarser() {
        // A wavy surface with 180 000 triangles.
        let count = 301;
        #[allow(clippy::cast_precision_loss, reason = "small numbers")]
        let heights = (0..count * count).map(|at| ((at % count) as f64 / 20.0).sin()).collect();
        let grid = HeightFieldSpec {
            rows: count,
            columns: count,
            half_lengths: [10.0, 10.0],
            depth: 1.0,
            heights,
        };
        let terrain = Solid::terrain(&grid);
        assert!(terrain.triangles.len() <= 2 * MOST_LINES * (MOST_LINES + 4));
        assert!(terrain.normals.iter().all(|normal| normal.z >= 0.0));
        let side = u32::try_from(count).unwrap();
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_precision_loss,
            reason = "as in files"
        )]
        let vertices = grid.heights.iter().zip(0..).map(|(height, at): (_, u32)| {
            Vec3::new((at % side) as f32 / 15.0, (at / side) as f32 / 15.0, *height as f32)
        });
        let squares = (1..side).flat_map(|row| (1..side).map(move |column| row * side + column));
        let triangles =
            squares.flat_map(|at| halves([at - side - 1, at - side, at, at - 1])).collect();
        let detailed = Mesh { vertices: vertices.collect(), triangles, ..Mesh::default() };
        assert_eq!(detailed.triangles.len(), 180_000);
        let coarse = Solid::mesh(&detailed);
        assert!((10_000..60_000).contains(&coarse.triangles.len()), "{}", coarse.triangles.len());
    }
}
