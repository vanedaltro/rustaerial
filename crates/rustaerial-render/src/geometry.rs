//! The triangles of basic solids.
//!
//! All have the size one and are stretched when they are drawn. Seen from outside, the
//! corners of a triangle go against the clock.

use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::ops::Range;

use rustaerial_math::Vec3;

use crate::instance::narrow;

/// How many numbers a corner has: position, normal, to which end of a capsule it belongs,
/// which is -1, 0 or 1, and its place in a flat picture, from the top left corner.
pub(crate) const VERTEX_SIZE: usize = 9;

/// How many flat sides a round solid has. Its surface is then at most 0.12 % of the radius
/// too deep, and that of a ball, which has flat steps from pole to pole too, 0.24 %.
const SIDES: u32 = 64;

/// The solids that every world has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) enum Solid {
    /// The square from -1 to 1 in the plane z = 0, seen from above.
    Square,
    /// The same with corners close to its middle, for planes without end. Places in a
    /// picture are counted from its middle, where they are exact.
    Endless,
    /// From -1 to 1 along all axes.
    Cube,
    /// Radius one.
    Ball,
    /// Two halves of a ball, which belong to its ends, and a side between them.
    Capsule,
    /// Radius one, from -1 to 1 along z.
    Cylinder,
    /// Radius one at z = 0, with its tip at z = 1.
    Cone,
}

impl Solid {
    pub const ALL: [Self; 7] = [
        Self::Square,
        Self::Endless,
        Self::Cube,
        Self::Ball,
        Self::Capsule,
        Self::Cylinder,
        Self::Cone,
    ];
}

/// The corners and triangles of several solids, one after the other.
#[derive(Clone, Debug, Default)]
pub(crate) struct Geometry {
    pub vertices: Vec<[f32; VERTEX_SIZE]>,
    /// Numbers of corners, three for each triangle.
    pub indices: Vec<u32>,
    /// The part of `indices` of each solid. First those of [`Solid::ALL`].
    pub parts: Vec<Range<u32>>,
}

impl Geometry {
    /// The basic solids.
    pub fn basic() -> Self {
        let mut geometry = Self::default();
        for solid in Solid::ALL {
            geometry.begin();
            match solid {
                Solid::Square => geometry.face(Vec3::ZERO, X, Y),
                Solid::Endless => geometry.endless(),
                Solid::Cube => {
                    for (normal, across, up) in [(X, Y, Z), (Y, Z, X), (Z, X, Y)] {
                        geometry.face(normal, across, up);
                        geometry.face(-normal, up, across);
                    }
                }
                Solid::Ball => geometry.round(&BALL),
                Solid::Capsule => {
                    for part in &CAPSULE {
                        geometry.round(part);
                    }
                }
                Solid::Cylinder => {
                    geometry.mantle([(-1.0, 1.0), (1.0, 1.0)], 0.0);
                    geometry.disc(-1.0, false);
                    geometry.disc(1.0, true);
                }
                Solid::Cone => {
                    geometry.mantle([(0.0, 1.0), (1.0, 0.0)], 1.0);
                    geometry.disc(0.0, false);
                }
            }
        }
        geometry
    }

    /// Starts another solid, which gets everything that is added from now on.
    pub fn begin(&mut self) {
        let start = self.next_index();
        self.parts.push(start..start);
    }

    /// Adds a corner to the present solid and returns its number.
    pub fn corner(
        &mut self,
        position: Vec3<f64>,
        normal: Vec3<f64>,
        end: f64,
        picture: [f64; 2],
    ) -> u32 {
        let number = count(self.vertices.len());
        let [x, y, z] = position.to_array().map(narrow);
        let [across, up, out] = normal.to_array().map(narrow);
        let [s, t] = picture.map(narrow);
        self.vertices.push([x, y, z, across, up, out, narrow(end), s, t]);
        number
    }

    /// Adds a triangle to the present solid.
    pub fn triangle(&mut self, corners: [u32; 3]) {
        self.indices.extend(corners);
        let end = self.next_index();
        if let Some(part) = self.parts.last_mut() {
            part.end = end;
        }
    }

    fn next_index(&self) -> u32 {
        count(self.indices.len())
    }

    /// A square with this centre. `across` and `up` are half its sides, and their vector
    /// product points outwards.
    fn face(&mut self, center: Vec3<f64>, across: Vec3<f64>, up: Vec3<f64>) {
        let normal = across.cross(up);
        let corners = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, y)| {
            let place = center + across * x + up * y;
            // Upright on walls, and never mirrored on the front.
            let (right, top) = match normal {
                Vec3 { x, .. } if x != 0.0 => (place.y, place.z),
                Vec3 { y, .. } if y != 0.0 => (place.x, place.z),
                _ => (place.x, place.y),
            };
            self.corner(place, normal, 0.0, [0.5 + 0.5 * right, 0.5 - 0.5 * top])
        });
        self.triangle([corners[0], corners[1], corners[2]]);
        self.triangle([corners[0], corners[2], corners[3]]);
    }

    /// Squares around each other, each with a quarter of the size of the last one. So the
    /// triangles near the camera are small, and what is between their corners is exact.
    fn endless(&mut self) {
        let mut square = |size: f64| {
            [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, y)| {
                let picture = [0.5 * x * size, -0.5 * y * size];
                self.corner(X * (x * size) + Y * (y * size), Z, 0.0, picture)
            })
        };
        let squares: [_; 9] =
            std::array::from_fn(|step| square(0.25_f64.powf(f64::from(count(step)))));
        for pair in squares.windows(2) {
            let (outer, inner) = (pair[0], pair[1]);
            for side in 0..4 {
                let next = (side + 1) % 4;
                self.triangle([outer[side], outer[next], inner[next]]);
                self.triangle([outer[side], inner[next], inner[side]]);
            }
        }
        let [a, b, c, d] = squares[squares.len() - 1];
        self.triangle([a, b, c]);
        self.triangle([a, c, d]);
    }

    /// The side of a cylinder or cone between two rings of height and radius, lower one
    /// first. `rise` is how much the normal points up for each part outwards.
    fn mantle(&mut self, rings: [(f64, f64); 2], rise: f64) {
        let scale = 1.0 / rise.hypot(1.0);
        let mut last = None;
        for side in 0..=SIDES {
            let out = around(side);
            let normal = (out + Z * rise) * scale;
            let [low, high] = rings.map(|(z, radius)| {
                let picture = [f64::from(side) / f64::from(SIDES), 0.5 - 0.5 * z];
                self.corner(out * radius + Z * z, normal, 0.0, picture)
            });
            if let Some((last_low, last_high)) = last.replace((low, high)) {
                self.triangle([last_low, low, high]);
                self.triangle([last_low, high, last_high]);
            }
        }
    }

    /// The end of a cylinder or cone.
    fn disc(&mut self, z: f64, is_top: bool) {
        let normal = if is_top { Z } else { -Z };
        let corner = |side| {
            let out = around(side);
            self.corner(out + Z * z, normal, 0.0, [0.5 + 0.5 * out.x, 0.5 + 0.5 * out.y])
        };
        let ring: Vec<u32> = (0..SIDES).map(corner).collect();
        for pair in ring[1..].windows(2) {
            let (a, b) = if is_top { (pair[0], pair[1]) } else { (pair[1], pair[0]) };
            self.triangle([ring[0], a, b]);
        }
    }

    /// A part of a ball, or of the side of a capsule.
    fn round(&mut self, part: &Round) {
        let Round { angles: [from, to], steps, ends, rows } = part;
        let mut last: Vec<u32> = Vec::new();
        for step in 0..=*steps {
            let share = f64::from(step) / f64::from(*steps);
            let between = |[a, b]: [f64; 2]| a + (b - a) * share;
            let (z, radius) = (between([*from, *to]) * PI / 2.0).sin_cos();
            let (end, row) = (between(*ends), between(*rows));
            let ring: Vec<u32> = (0..=SIDES)
                .map(|side| {
                    let out = around(side) * radius + Z * z;
                    let picture = [f64::from(side) / f64::from(SIDES), row];
                    self.corner(out, out, end, picture)
                })
                .collect();
            for (low, high) in last.windows(2).zip(ring.windows(2)) {
                self.triangle([low[0], low[1], high[1]]);
                self.triangle([low[0], high[1], high[0]]);
            }
            last = ring;
        }
    }

    /// Adds a solid with any surface. Edges between triangles are round if the cosine of the
    /// angle between them is above `smooth`. `picture` has the place of a
    /// corner of a triangle in a flat picture. Triangles that make no sense are left out.
    pub fn surface(
        &mut self,
        vertices: &[Vec3<f64>],
        triangles: &[[u32; 3]],
        smooth: f64,
        picture: impl Fn(usize, usize) -> [f64; 2],
    ) {
        self.begin();
        // Twice the area along the normal of each triangle, and its direction.
        let normals: Vec<_> = triangles
            .iter()
            .map(|corners| {
                let [a, b, c] = corners.map(|corner| vertices.get(corner as usize).copied());
                let (a, b, c) = (a?, b?, c?);
                let area = (b - a).cross(c - a);
                let length = area.norm();
                (length > 0.0 && length.is_finite()).then(|| (area, area * (1.0 / length)))
            })
            .collect();
        // Which triangles each vertex has: `around[first[v]..first[v + 1]]`.
        let good = || (0..).zip(triangles).zip(&normals).filter(|(_, normal)| normal.is_some());
        let mut first = vec![0_usize; vertices.len() + 1];
        for ((_, corners), _) in good() {
            for &corner in corners {
                first[corner as usize + 1] += 1;
            }
        }
        for vertex in 1..first.len() {
            first[vertex] += first[vertex - 1];
        }
        let mut next = first.clone();
        let mut around = vec![0_usize; first[vertices.len()]];
        for ((number, corners), _) in good() {
            for &corner in corners {
                around[next[corner as usize]] = number;
                next[corner as usize] += 1;
            }
        }

        let mut known = HashMap::new();
        for (number, (corners, normal)) in triangles.iter().zip(&normals).enumerate() {
            let Some((area, own)) = normal else { continue };
            let mut place = 0;
            let made = corners.map(|corner| {
                let vertex = corner as usize;
                let neighbours = &around[first[vertex]..first[vertex + 1]];
                let mut sum = Vec3::ZERO;
                // The tip of a fine cone would take the square of their number.
                if neighbours.len() <= MOST_AROUND {
                    let normals = neighbours.iter().filter_map(|&other| normals[other]);
                    for (area, _) in normals.filter(|(_, other)| other.dot(*own) > smooth) {
                        sum += area;
                    }
                } else {
                    sum = *area;
                }
                let normal = sum * (1.0 / sum.norm());
                let picture = picture(number, place);
                place += 1;
                let bits = normal.to_array().map(|part| narrow(part).to_bits());
                let key = (corner, bits, picture.map(|part| narrow(part).to_bits()));
                *known
                    .entry(key)
                    .or_insert_with(|| self.corner(vertices[vertex], normal, 0.0, picture))
            });
            self.triangle(made);
        }
    }
}

/// With more triangles, a vertex gets no smooth surface.
const MOST_AROUND: usize = 100;

/// Rings of a round solid from below to above.
struct Round {
    /// The first and the last: -1 at the lower pole, 0 at the equator and 1 at the upper pole.
    angles: [f64; 2],
    steps: u32,
    /// To which end of a capsule the first and the last ring belong.
    ends: [f64; 2],
    /// Where they are in a picture, from its top.
    rows: [f64; 2],
}

const BALL: Round =
    Round { angles: [-1.0, 1.0], steps: SIDES / 2, ends: [0.0; 2], rows: [1.0, 0.0] };
/// Each part has the whole picture, as in MuJoCo.
const CAPSULE: [Round; 3] = [
    Round { angles: [-1.0, 0.0], steps: SIDES / 4, ends: [-1.0; 2], rows: [1.0, 0.0] },
    Round { angles: [0.0; 2], steps: 1, ends: [-1.0, 1.0], rows: [1.0, 0.0] },
    Round { angles: [0.0, 1.0], steps: SIDES / 4, ends: [1.0; 2], rows: [1.0, 0.0] },
];

const X: Vec3<f64> = Vec3::new(1.0, 0.0, 0.0);
const Y: Vec3<f64> = Vec3::new(0.0, 1.0, 0.0);
const Z: Vec3<f64> = Vec3::new(0.0, 0.0, 1.0);

/// A point on the circle of radius one.
fn around(side: u32) -> Vec3<f64> {
    // The last point is exactly the first, so that there is no gap.
    let (sin, cos) = (f64::from(side % SIDES) / f64::from(SIDES) * TAU).sin_cos();
    Vec3::new(cos, sin, 0.0)
}

/// More than 2^32 corners would not fit into any card, and [`Geometry`] is checked
/// before it goes there.
fn count(length: usize) -> u32 {
    u32::try_from(length).unwrap_or(u32::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The volume inside of a solid whose ends are moved apart, from its triangles. It is
    /// right only if they are closed and all go around the right way.
    fn volume(solid: Solid, half_length: f64) -> f64 {
        let geometry = Geometry::basic();
        let Range { start, end } = geometry.parts[solid as usize].clone();
        let corner = |index: &u32| {
            let [x, y, z, _, _, _, end, ..] = geometry.vertices[*index as usize].map(f64::from);
            Vec3::new(x, y, z + end * half_length)
        };
        let triangles = geometry.indices[start as usize..end as usize].as_chunks::<3>().0;
        triangles
            .iter()
            .map(|triangle| {
                let [a, b, c] = triangle.each_ref().map(corner);
                a.dot(b.cross(c)) / 6.0
            })
            .sum()
    }

    #[test]
    fn solids_are_closed_and_face_outwards() {
        // A ring of 64 corners has 0.16 % less area than its circle. For a ball, 32 flat
        // steps from pole to pole take away 0.24 % more.
        for (solid, half_length, exact) in [
            (Solid::Cube, 0.0, 8.0),
            (Solid::Ball, 0.0, 4.0 / 3.0 * PI),
            (Solid::Capsule, 0.0, 4.0 / 3.0 * PI),
            (Solid::Capsule, 2.0, 4.0 / 3.0 * PI + 4.0 * PI),
            (Solid::Cylinder, 0.0, 2.0 * PI),
            (Solid::Cone, 0.0, PI / 3.0),
        ] {
            let ratio = volume(solid, half_length) / exact;
            assert!((0.9959..=1.0 + 1e-6).contains(&ratio), "{solid:?}: {ratio}");
        }
    }

    #[test]
    fn normals_point_the_way_the_triangles_do() {
        let geometry = Geometry::basic();
        for triangle in geometry.indices.as_chunks::<3>().0 {
            let corners = triangle.map(|at| geometry.vertices[at as usize]);
            let place = |[x, y, z, ..]: [f32; VERTEX_SIZE]| Vec3::new(x, y, z);
            let [a, b, c] = corners.map(place);
            let normal = (b - a).cross(c - a);
            for corner in corners {
                let own = Vec3::new(corner[3], corner[4], corner[5]);
                assert!((own.norm() - 1.0).abs() < 1e-6);
                // At the poles and along the equator some triangles have no area.
                assert!(normal.dot(own) >= -1e-6, "{corners:?}");
            }
        }
    }

    #[test]
    fn flat_edges_are_round_and_sharp_ones_stay() {
        // A roof: two sides of 1 m that go up by `rise`, and a triangle that does not exist.
        let normals = |rise: f64| {
            let vertices = [
                Vec3::new(-1.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, rise),
                Vec3::new(0.0, 1.0, rise),
                Vec3::new(1.0, 0.0, 0.0),
            ];
            let mut geometry = Geometry::default();
            geometry.surface(
                &vertices,
                &[[0, 1, 2], [1, 3, 2], [0, 1, 9], [0, 0, 1]],
                0.8,
                |_, _| [0.0; 2],
            );
            assert_eq!(geometry.indices.len(), 6);
            geometry.vertices
        };
        // Two corners are shared, and look straight up.
        let flat = normals(0.1);
        assert_eq!(flat.len(), 4);
        assert!((flat[1][5] - 1.0).abs() < 1e-6, "{flat:?}");
        assert_eq!(normals(1.0).len(), 6);
    }
}
