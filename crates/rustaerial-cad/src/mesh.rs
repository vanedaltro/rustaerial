//! Triangles from files: joins what belongs together, repairs what has only one answer,
//! and says why something has no volume. Nothing is changed or left out without a word.

mod edges;
mod nesting;

use std::collections::HashMap;
use std::sync::Arc;

use rustaerial_math::{SymMat3, Vec3};
use rustscape_multibody::{MassProperties, Mesh};

use crate::names::count;
use crate::{Mass, Shape, Surface};

/// Corners nearer than this part of the size of a mesh are the same one, if edges would not
/// meet otherwise. The same as in `rustscape-multibody`, which joins them.
const NEAR: f64 = 1e-6;

/// No model can have anything farther from its origin, in m. MuJoCo's limit is the same.
const FARTHEST: f64 = 1_073_741_824.0;

/// Triangles of one part or of one material, as a file has them.
#[derive(Debug, Default)]
pub(crate) struct Piece {
    pub name: String,
    pub color: Option<[f64; 3]>,
    pub surface: Surface,
}

/// What came out of a piece.
#[derive(Debug)]
pub(crate) struct Checked {
    pub shape: Shape,
    /// What was repaired, and what is wrong. Each completes "the part ...".
    pub problems: Vec<String>,
}

/// Makes a shape of a piece. The error completes "the part ..." too.
pub(crate) fn checked(piece: Piece) -> Result<Checked, String> {
    let Piece { name, color, surface: raw } = piece;
    let mut problems = Vec::new();
    let (surface, volume) = match joined(&raw, &mut problems)? {
        Some(mut surface) => {
            let volume = measured(&mut surface, &mut problems);
            (Some(surface), volume)
        }
        None => (None, None),
    };
    // MuJoCo needs four different corners to show something.
    let is_shown = surface.as_ref().is_some_and(|own| own.points.len() > 3);
    if surface.is_some() && !is_shown {
        problems.push("is a single triangle, which cannot be shown".into());
    }
    let shape = Shape { name, color, surface: surface.filter(|_| is_shown), volume };
    Ok(Checked { shape, problems })
}

/// Makes shapes of pieces that belong together, such as those of one object with several
/// materials. Pieces that are open alone and closed together are one solid.
pub(crate) fn shapes(pieces: Vec<Piece>) -> Result<Vec<Checked>, (String, String)> {
    let is_open = |piece: &Piece| {
        let surface = joined(&piece.surface, &mut Vec::new());
        surface.is_ok_and(|own| own.is_some_and(|own| edges::gap(&own.triangles).is_some()))
    };
    let mut found: Vec<Vec<Piece>> = Vec::new();
    if pieces.len() > 1 {
        let open: Vec<bool> = pieces.iter().map(is_open).collect();
        let groups = touching(&pieces, &open);
        let mut place: HashMap<usize, usize> = HashMap::new();
        for (piece, group) in pieces.into_iter().zip(groups) {
            let next = found.len();
            let place = *place.entry(group).or_insert(next);
            if place == next {
                found.push(Vec::new());
            }
            found[place].push(piece);
        }
    } else {
        found.push(pieces);
    }
    let mut shapes = Vec::new();
    for group in found {
        let whole = (group.len() > 1).then(|| together(&group));
        if let Some(whole) = whole.filter(|whole| !is_open(whole)) {
            let name = whole.name.clone();
            let mut own = checked(whole).map_err(|why| (name, why))?;
            let (first, last) = (&group[0].name, &group[group.len() - 1].name);
            own.problems.push(format!(
                "is made of {} surfaces, from '{first}' to '{last}', which are only closed \
                 together; it has the colour of the largest",
                group.len()
            ));
            shapes.push(own);
            continue;
        }
        for piece in group {
            let name = piece.name.clone();
            shapes.push(checked(piece).map_err(|why| (name, why))?);
        }
    }
    Ok(shapes)
}

/// The number of the group of each piece. Open pieces that share corners are in one group.
fn touching(pieces: &[Piece], open: &[bool]) -> Vec<usize> {
    let mut groups = edges::Groups::new(pieces.len());
    let mut owner: HashMap<[u64; 3], usize> = HashMap::new();
    for (index, piece) in pieces.iter().enumerate().filter(|(index, _)| open[*index]) {
        for point in &piece.surface.points {
            // Adding zero makes both zeros the same.
            let key = point.to_array().map(|x| (x + 0.0).to_bits());
            let other = *owner.entry(key).or_insert(index);
            groups.join(index, other);
        }
    }
    (0..pieces.len()).map(|index| groups.first(index)).collect()
}

/// All triangles of several pieces, with the name of the first and the colour of the largest.
fn together(pieces: &[Piece]) -> Piece {
    let mut surface = Surface::default();
    for piece in pieces {
        surface.append(&piece.surface);
    }
    let largest = pieces.iter().max_by(|a, b| a.surface.area().total_cmp(&b.surface.area()));
    Piece { name: pieces[0].name.clone(), color: largest.and_then(|own| own.color), surface }
}

/// The same triangles with each corner once, and without those that have no area. `None`
/// if nothing is left.
fn joined(raw: &Surface, problems: &mut Vec<String>) -> Result<Option<Surface>, String> {
    if raw.triangles.is_empty() {
        problems.push("has no triangles".into());
        return Ok(None);
    }
    for point in &raw.points {
        if !point.is_finite() {
            return Err("has a corner that is no number or infinite".into());
        }
        if point.to_array().iter().any(|x| x.abs() > FARTHEST) {
            return Err(format!("has a corner more than {FARTHEST} m away"));
        }
    }
    let corners: Vec<[f64; 3]> = raw.points.iter().map(|point| point.to_array()).collect();
    let triangles = raw.triangles.iter().map(|own| own.map(|k| k as usize)).collect();
    let mut empty = || {
        problems.push("has only triangles without an area".into());
        Ok(None)
    };
    let mesh = match Mesh::new("", corners, triangles) {
        Ok(mesh) => mesh,
        Err(error) if error.message.contains("no triangles with an area") => return empty(),
        Err(error) => {
            let why = error.message.rsplit("``: ").next().unwrap_or_default();
            return Err(format!("cannot be used: {why}"));
        }
    };
    let Some(surface) = from_mesh(&mesh) else { return Err("has too many corners".into()) };
    let [low, high] = surface.bounds(&rustaerial_math::Frame::IDENTITY);
    if surface.area() <= NEAR * NEAR * (high - low).dot(high - low) {
        return empty();
    }
    // Those that were joined with a near one are still in the list, and nothing uses them.
    let (mut surface, unused) = surface.without_unused();
    if unused > 0 {
        problems.push(format!("had {} joined that nearly met others", count(unused, "corner")));
    }
    let doubled = without_doubles(&mut surface.triangles);
    if doubled > 0 {
        problems.push(format!("had {} twice, now counted once", count(doubled, "triangle")));
    }
    Ok(Some(surface.without_unused().0))
}

/// `None` if it has more corners than 32 bits can count, which the limits do not allow.
pub(crate) fn from_mesh(mesh: &Mesh) -> Option<Surface> {
    let number = |corner: usize| u32::try_from(corner).ok();
    let triangles =
        mesh.triangles().iter().map(|[a, b, c]| Some([number(*a)?, number(*b)?, number(*c)?]));
    Some(Surface {
        points: mesh.corners().iter().copied().map(Vec3::from_array).collect(),
        triangles: triangles.collect::<Option<_>>()?,
    })
}

/// Leaves out triangles that are there twice, and says how many. If each one is there from
/// both sides, as some programs write surfaces that should be seen from both, one side stays.
fn without_doubles(triangles: &mut Vec<[u32; 3]>) -> usize {
    /// The corners in a fixed order, and whether they go that way round.
    fn sorted([a, b, c]: [u32; 3]) -> ([u32; 3], bool) {
        let least = a.min(b).min(c);
        let [a, b, c] = if least == a {
            [a, b, c]
        } else if least == b {
            [b, c, a]
        } else {
            [c, a, b]
        };
        if b < c { ([a, b, c], false) } else { ([a, c, b], true) }
    }
    let before = triangles.len();
    let mut sides: HashMap<[u32; 3], [bool; 2]> = HashMap::with_capacity(before);
    triangles.retain(|triangle| {
        let (key, side) = sorted(*triangle);
        !std::mem::replace(&mut sides.entry(key).or_default()[usize::from(side)], true)
    });
    if sides.values().all(|[one, other]| *one && *other) {
        triangles.retain(|triangle| sides.remove(&sorted(*triangle).0).is_some());
    }
    before - triangles.len()
}

/// The volume, after repairs that have only one answer.
fn measured(surface: &mut Surface, problems: &mut Vec<String>) -> Option<Mass> {
    let [low, high] = surface.bounds(&rustaerial_math::Frame::IDENTITY);
    let size = (high - low).norm();
    if edges::gap(&surface.triangles).is_some() {
        let stitched = edges::stitch(surface, NEAR * size);
        if stitched > 0 {
            problems.push(format!(
                "had {} with corners of other triangles on them, now divided there, which changes \
                 no shape",
                count(stitched, "edge")
            ));
        }
        let turned = edges::turn(&mut surface.triangles);
        if turned > 0 {
            problems.push(format!(
                "had {} turned that faced another way than those beside them",
                count(turned, "triangle")
            ));
        }
    }
    if let Some(gap) = edges::gap(&surface.triangles) {
        let [from, to] = gap.edge.map(|corner| shown(surface.points[corner as usize]));
        let (number, what) = (count(gap.count, "edge"), gap.what());
        let help = hull(surface).and_then(|hull| solid(&hull)).map_or(String::new(), |own| {
            format!(" (of {} cm3)", crate::write::rounded(own.mass * 1e6, 3))
        });
        problems.push(format!(
            "has no known volume, because its surface is not closed: {number} {what}, the first \
             from {from} to {to} mm; repair it, or set 'hull' for the volume of its convex \
             hull{help} or 'wall' for the thickness of its walls"
        ));
        return None;
    }
    let solids = nesting::solids(surface, problems);
    let volume = solid(&solids);
    let [x, y, z] = (high - low).to_array();
    match volume {
        // More than fits into the box around it.
        Some(own) if own.mass > x * y * z * (1.0 + 1e-6) => {
            problems.push(format!(
                "has no known volume: its closed surfaces have {} cm3 together, which is more \
                 than the box around it, so they overlap",
                crate::write::rounded(own.mass * 1e6, 4)
            ));
            None
        }
        Some(own) => Some(own),
        None => {
            problems.push(
                "has no known volume, because its surface encloses nothing or contradicts itself; \
                 set 'hull' or 'wall' for it"
                    .into(),
            );
            None
        }
    }
}

/// A place as messages write it, in mm.
fn shown(point: Vec3<f64>) -> String {
    let [x, y, z] = point.to_array().map(|x| crate::write::rounded(x * 1e3, 6));
    format!("({x}, {y}, {z})")
}

/// The mass of what is inside a closed surface, at a density of one.
fn solid(surface: &Surface) -> Option<Mass> {
    let origin = *surface.points.first()?;
    let volume: f64 = surface.triangles.iter().map(|own| part(&surface.points, *own, origin)).sum();
    let corners: Vec<[f64; 3]> = surface.points.iter().map(|point| point.to_array()).collect();
    let triangles: Vec<[usize; 3]> =
        surface.triangles.iter().map(|own| own.map(|k| k as usize)).collect();
    let own =
        crate::mass::from_rustscape(&MassProperties::solid(volume, &corners, &triangles).ok()?);
    own.is_possible().then_some(own)
}

/// The volume between a triangle and a point, below zero if it faces the point.
fn part(points: &[Vec3<f64>], triangle: [u32; 3], from: Vec3<f64>) -> f64 {
    let [a, b, c] = triangle.map(|corner| points[corner as usize] - from);
    a.dot(b.cross(c)) / 6.0
}

/// The convex hull. `None` if everything is in one plane.
pub(crate) fn hull(surface: &Surface) -> Option<Surface> {
    // The search needs numbers with 24 bits, which are also what the files of a model have.
    let points: Vec<Vec3<f64>> =
        surface.points.iter().map(|point| point.cast::<f32>().cast()).collect();
    let triangles = rustaerial_model::convex_hull(&points).ok()?;
    Some(Surface { points, triangles }.without_unused().0)
}

impl Mass {
    /// What a shape weighs at a density of one if it is only a wall with this thickness, or
    /// is filled up to its convex hull.
    pub(crate) fn of_wall(shape: &Arc<Shape>, thickness: f64) -> Option<Self> {
        shape.surface.as_ref()?.shell(thickness)
    }

    pub(crate) fn of_hull(shape: &Arc<Shape>) -> Option<Self> {
        solid(&hull(shape.surface.as_ref()?)?)
    }
}

impl Surface {
    fn append(&mut self, other: &Self) {
        let first = u32::try_from(self.points.len()).unwrap_or(u32::MAX);
        self.points.extend(&other.points);
        self.triangles
            .extend(other.triangles.iter().map(|own| own.map(|k| k.saturating_add(first))));
    }

    /// In m².
    pub(crate) fn area(&self) -> f64 {
        self.triangles.iter().map(|own| self.normal(*own).norm() * 0.5).sum()
    }

    /// Across a triangle, with twice its area as length.
    fn normal(&self, triangle: [u32; 3]) -> Vec3<f64> {
        let [a, b, c] = triangle.map(|corner| self.points[corner as usize]);
        (b - a).cross(c - a)
    }

    /// The mass of a thin wall at a density of one, spread evenly over the surface.
    fn shell(&self, thickness: f64) -> Option<Mass> {
        let origin = *self.points.first()?;
        let (mut area, mut first) = (0.0, Vec3::ZERO);
        // The sums of x·x, y·y, z·z, x·y, x·z and y·z over the surface.
        let mut second = [0.0; 6];
        for triangle in &self.triangles {
            let own = 0.5 * self.normal(*triangle).norm();
            let corners = triangle.map(|corner| self.points[corner as usize] - origin);
            let sum = corners[0] + corners[1] + corners[2];
            area += own;
            first += sum * (own / 3.0);
            let (sum, corners) = (sum.to_array(), corners.map(Vec3::to_array));
            let pairs = [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)];
            for (total, (i, k)) in second.iter_mut().zip(pairs) {
                let same: f64 = corners.iter().map(|corner| corner[i] * corner[k]).sum();
                *total += own / 12.0 * (same + sum[i] * sum[k]);
            }
        }
        if area <= 0.0 {
            return None;
        }
        let center = first * (1.0 / area);
        let [xx, yy, zz, xy, xz, yz] = second;
        let about_origin =
            SymMat3 { xx: yy + zz, yy: xx + zz, zz: xx + yy, xy: -xy, xz: -xz, yz: -yz };
        let point = SymMat3::diagonal(Vec3::splat(center.dot(center))) - SymMat3::outer(center);
        let inertia = (about_origin - point * area) * thickness;
        let own = Mass { mass: area * thickness, center: origin + center, inertia };
        own.is_possible().then_some(own)
    }

    /// The same without corners that no triangle has, and how many there were.
    fn without_unused(self) -> (Self, usize) {
        let mut numbers = vec![u32::MAX; self.points.len()];
        let mut points = Vec::with_capacity(self.points.len());
        let mut triangles = self.triangles;
        for corner in triangles.iter_mut().flatten() {
            let number = &mut numbers[*corner as usize];
            if *number == u32::MAX {
                *number = u32::try_from(points.len()).unwrap_or(u32::MAX);
                points.push(self.points[*corner as usize]);
            }
            *corner = *number;
        }
        let unused = self.points.len() - points.len();
        (Self { points, triangles }, unused)
    }
}
