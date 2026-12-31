//! Boxes, cylinders, capsules and spheres around points.

use rustaerial_math::{Frame, Mat3};

use super::{Triangle, Vector, hull};
use crate::{Piece, Surface};

/// Corners around the round shapes, only for measuring them.
const AROUND: u32 = 48;

/// MuJoCo refuses shapes without a height.
pub(super) const THIN: f64 = 1e-5;

/// Simple shapes around a convex one. Of the capsules, corners can stick out.
pub(super) fn candidates(shape: &Surface) -> Vec<Piece> {
    let points = &shape.points;
    let mut found = Vec::new();
    let mut ups = directions(&hull::faces(shape));
    // The axis of a rod with round ends is across all that its side looks to.
    let side = ups.first().copied().unwrap_or(Vector::ZERO);
    let across = ups.iter().take(6).map(|own| side.cross(*own));
    let across = across.max_by(|a, b| a.norm().total_cmp(&b.norm()));
    ups.extend(across.filter(|own| own.norm() > 0.05).map(|own| own * (1.0 / own.norm())));
    for up in ups {
        let axes = axes_with(up);
        let flat: Vec<[f64; 2]> =
            points.iter().map(|point| axes.transpose_mul(*point)).map(|p| [p.x, p.y]).collect();
        let heights = points.iter().map(|point| up.dot(*point));
        let [low, high] = range(heights);
        let (middle, half) = (f64::midpoint(low, high), (0.5 * (high - low)).max(THIN));
        found.push(rectangle(&axes, &flat, middle, half));

        let (center, radius) = circle(&flat);
        let radius = radius.max(THIN);
        let position = axes * Vector::new(center[0], center[1], middle);
        let frame = Frame { rotation: axes, position };
        found.push(Piece::Cylinder { frame, radius, half_length: half });
        if half > radius {
            found.push(Piece::Capsule { frame, radius, half_length: half - radius });
        }
    }
    let [low, high] = shape.bounds(&Frame::IDENTITY);
    let center = (low + high) * 0.5;
    let radius = points.iter().map(|point| (*point - center).norm()).fold(THIN, f64::max);
    found.push(Piece::Sphere { center, radius });
    found
}

/// The directions in which most of the surface looks, and the axes of the part.
pub(super) fn directions(faces: &[Triangle]) -> Vec<Vector> {
    let mut found = normals(faces, 6);
    let axes = [Vector::new(0.0, 0.0, 1.0), Vector::new(1.0, 0.0, 0.0), Vector::new(0.0, 1.0, 0.0)];
    for axis in axes {
        if found.iter().all(|own| !is_along(*own, axis)) {
            found.push(axis);
        }
    }
    found
}

/// Whether two directions are the same or opposite, within a quarter of a degree.
pub(super) fn is_along(a: Vector, b: Vector) -> bool {
    a.dot(b).abs() > 0.99999
}

/// The normals with the most area, without telling front from back.
pub(super) fn normals(faces: &[Triangle], most: usize) -> Vec<Vector> {
    let mut known: Vec<(Vector, f64)> = faces
        .iter()
        .filter_map(|[a, b, c]| {
            let normal = (*b - *a).cross(*c - *a);
            let length = normal.norm();
            (length > 0.0).then(|| (normal * (1.0 / length), length))
        })
        .collect();
    known.sort_by(|a, b| b.1.total_cmp(&a.1));
    let mut sums: Vec<(Vector, f64)> = Vec::new();
    // Behind the largest triangles there are only those of round faces.
    for (normal, area) in known.into_iter().take(400) {
        match sums.iter_mut().find(|(own, _)| is_along(*own, normal)) {
            Some((_, sum)) => *sum += area,
            None => sums.push((normal, area)),
        }
    }
    sums.sort_by(|a, b| b.1.total_cmp(&a.1));
    sums.into_iter().take(most).map(|(normal, _)| normal).collect()
}

/// Axes of which the third is given, as columns.
pub(crate) fn axes_with(z: Vector) -> Mat3<f64> {
    let side =
        if z.x.abs() < 0.9 { Vector::new(1.0, 0.0, 0.0) } else { Vector::new(0.0, 1.0, 0.0) };
    let y = z.cross(side);
    let y = y * (1.0 / y.norm());
    Mat3::from_rows(y.cross(z), y, z).transpose()
}

fn range(values: impl Iterator<Item = f64>) -> [f64; 2] {
    values
        .fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], own| [low.min(own), high.max(own)])
}

/// The box with the smallest base. One of its sides lies on a side of the outline.
fn rectangle(axes: &Mat3<f64>, flat: &[[f64; 2]], middle: f64, half: f64) -> Piece {
    let outline = outline(flat);
    let mut best = (f64::INFINITY, [1.0, 0.0], [0.0; 2], [0.0; 2]);
    let next = outline.iter().cycle().skip(1);
    let sides = outline.iter().zip(next).map(|(a, b)| [b[0] - a[0], b[1] - a[1]]);
    // First along the axes of the part, which gives the more readable numbers.
    for [x, y] in std::iter::once([1.0, 0.0]).chain(sides) {
        let length = f64::hypot(x, y);
        if length <= 0.0 {
            continue;
        }
        let [c, s] = [x / length, y / length];
        let u = range(outline.iter().map(|p| c * p[0] + s * p[1]));
        let v = range(outline.iter().map(|p| c * p[1] - s * p[0]));
        let area = (u[1] - u[0]) * (v[1] - v[0]);
        if area < best.0 * (1.0 - 1e-9) {
            best = (area, [c, s], u, v);
        }
    }
    let (_, [c, s], u, v) = best;
    let turned = Mat3::from_rows(
        Vector::new(c, -s, 0.0),
        Vector::new(s, c, 0.0),
        Vector::new(0.0, 0.0, 1.0),
    );
    let rotation = *axes * turned;
    let center = Vector::new(f64::midpoint(u[0], u[1]), f64::midpoint(v[0], v[1]), middle);
    let side = |[low, high]: [f64; 2]| (0.5 * (high - low)).max(THIN);
    Piece::Box {
        frame: Frame { rotation, position: rotation * center },
        half_lengths: Vector::new(side(u), side(v), half),
    }
}

/// The corners of the convex outline, against the clock. After Andrew, "Another efficient
/// algorithm for convex hulls in two dimensions", 1979.
fn outline(points: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    sorted.dedup();
    let half = |points: &mut dyn Iterator<Item = &[f64; 2]>| {
        let mut line: Vec<[f64; 2]> = Vec::new();
        for c in points {
            while let [.., a, b] = line.as_slice() {
                if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0.0 {
                    break;
                }
                line.pop();
            }
            line.push(*c);
        }
        line.pop();
        line
    };
    if sorted.len() < 3 {
        return sorted;
    }
    let mut below = half(&mut sorted.iter());
    below.append(&mut half(&mut sorted.iter().rev()));
    below
}

/// The smallest circle around points. After Welzl, "Smallest enclosing disks", 1991, as
/// three loops. The points of an outline are few, so their order does not matter.
fn circle(points: &[[f64; 2]]) -> ([f64; 2], f64) {
    let points = outline(points);
    let distance = |a: &[f64; 2], b: &[f64; 2]| f64::hypot(a[0] - b[0], a[1] - b[1]);
    let two = |a: &[f64; 2], b: &[f64; 2]| {
        ([f64::midpoint(a[0], b[0]), f64::midpoint(a[1], b[1])], 0.5 * distance(a, b))
    };
    let three = |a: &[f64; 2], b: &[f64; 2], c: &[f64; 2]| {
        let (bx, by, cx, cy) = (b[0] - a[0], b[1] - a[1], c[0] - a[0], c[1] - a[1]);
        let twice = 2.0 * (bx * cy - by * cx);
        let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
        let (x, y) = ((cy * b2 - by * c2) / twice, (bx * c2 - cx * b2) / twice);
        ([a[0] + x, a[1] + y], f64::hypot(x, y))
    };
    let is_in = |(center, radius): &([f64; 2], f64), point: &[f64; 2]| {
        distance(center, point) <= radius * (1.0 + 1e-9)
    };
    let mut own = (points.first().copied().unwrap_or_default(), 0.0);
    for (i, a) in points.iter().enumerate() {
        if is_in(&own, a) {
            continue;
        }
        own = (*a, 0.0);
        for (j, b) in points[..i].iter().enumerate() {
            if is_in(&own, b) {
                continue;
            }
            own = two(a, b);
            for c in &points[..j] {
                if !is_in(&own, c) {
                    own = three(a, b, c);
                }
            }
        }
    }
    own
}

/// The surface of a piece as triangles, and how far it can be outside of them.
pub(super) fn triangles(piece: &Piece) -> (Vec<Triangle>, f64) {
    let sagitta = |radius: f64| radius * (1.0 - (std::f64::consts::PI / f64::from(AROUND)).cos());
    let turned = |frame: &Frame<f64>, points: Vec<Triangle>| {
        let point = |point: Vector| frame.point_to_parent(point);
        points.into_iter().map(|own| own.map(point)).collect()
    };
    match piece {
        Piece::Hull(surface) => (hull::faces(surface), 0.0),
        Piece::Box { frame, half_lengths } => {
            let corner = |n: u32| {
                let side = |bit: u32| if n >> bit & 1 == 1 { 1.0 } else { -1.0 };
                half_lengths.component_mul(Vector::new(side(0), side(1), side(2)))
            };
            let sides = [
                [0, 2, 3, 1],
                [4, 5, 7, 6],
                [0, 1, 5, 4],
                [2, 6, 7, 3],
                [0, 4, 6, 2],
                [1, 3, 7, 5],
            ];
            let faces = sides.iter().flat_map(|side| {
                let [a, b, c, d] = side.map(corner);
                [[a, b, c], [a, c, d]]
            });
            (turned(frame, faces.collect()), 0.0)
        }
        Piece::Cylinder { frame, radius, half_length } => {
            let rings = [(0.0, -half_length), (*radius, -half_length), (*radius, *half_length)];
            let rings = [rings[0], rings[1], rings[2], (0.0, *half_length)];
            (turned(frame, lathe(&rings)), sagitta(*radius))
        }
        Piece::Capsule { frame, radius, half_length } => {
            (turned(frame, round(*radius, *half_length)), sagitta(*radius) * 2.0)
        }
        Piece::Sphere { center, radius } => {
            let frame = Frame { position: *center, ..Frame::IDENTITY };
            (turned(&frame, round(*radius, 0.0)), sagitta(*radius) * 2.0)
        }
    }
}

/// A capsule along z. Without a length it is a sphere.
fn round(radius: f64, half: f64) -> Vec<Triangle> {
    let steps = AROUND / 4;
    let ring = |step: u32, side: f64| {
        let angle = std::f64::consts::FRAC_PI_2 * f64::from(step) / f64::from(steps);
        (radius * angle.cos(), side * (half + radius * angle.sin()))
    };
    let below = (0..=steps).rev().map(|step| ring(step, -1.0));
    let above = (0..=steps).map(|step| ring(step, 1.0));
    lathe(&below.chain(above).collect::<Vec<_>>())
}

/// Rings around z, each a radius and a height, joined to a surface.
fn lathe(rings: &[(f64, f64)]) -> Vec<Triangle> {
    let point = |(radius, height): (f64, f64), step: u32| {
        let angle = std::f64::consts::TAU * f64::from(step % AROUND) / f64::from(AROUND);
        Vector::new(radius * angle.cos(), radius * angle.sin(), height)
    };
    let mut faces = Vec::new();
    for pair in rings.windows(2) {
        for step in 0..AROUND {
            let [a, b] = [point(pair[0], step), point(pair[0], step + 1)];
            let [c, d] = [point(pair[1], step + 1), point(pair[1], step)];
            faces.extend([[a, b, c], [a, c, d]]);
        }
    }
    faces
}

/// How far points stick out of a piece that is no hull. The distance to a convex shape is
/// the largest at a corner, so this is exact for the hull of the points.
pub(super) fn sticking_out(points: &[Vector], piece: &Piece) -> f64 {
    let height = |point: &Vector| match piece {
        Piece::Box { frame, half_lengths } => {
            let own = frame.point_to_child(*point);
            let side = |at: f64, half: f64| (at.abs() - half).max(0.0);
            let Vector { x, y, z } = *half_lengths;
            Vector::new(side(own.x, x), side(own.y, y), side(own.z, z)).norm()
        }
        Piece::Cylinder { frame, radius, half_length } => {
            let own = frame.point_to_child(*point);
            let beside = (f64::hypot(own.x, own.y) - radius).max(0.0);
            f64::hypot(beside, (own.z.abs() - half_length).max(0.0))
        }
        Piece::Capsule { frame, radius, half_length } => {
            let own = frame.point_to_child(*point);
            let beyond = (own.z.abs() - half_length).max(0.0);
            (Vector::new(own.x, own.y, beyond).norm() - radius).max(0.0)
        }
        Piece::Sphere { center, radius } => ((*point - *center).norm() - radius).max(0.0),
        Piece::Hull(shape) => hull::sticking_out(points, shape),
    };
    points.iter().map(height).fold(0.0, f64::max)
}
