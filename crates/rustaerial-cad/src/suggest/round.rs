//! Whether a shape is a propeller or something round, such as a motor.

use rustaerial_math::{Frame, Mat3, SymMat3, Vec3};

use crate::Surface;
use crate::collision::Nearest;

type Vector = Vec3<f64>;

/// Points of the surface that are looked at.
const SAMPLES: u32 = 480;

/// Sectors around an axis.
const SECTORS: usize = 24;

/// The most blades that are looked for.
const BLADES: u32 = 8;

/// A shape that looks the same after some turns about an axis.
#[derive(Clone, Copy, Debug)]
pub(super) struct Round {
    /// Its middle, in the frame of the shape.
    pub center: Vector,
    /// Length one. Its direction means nothing.
    pub axis: Vector,
    /// The radius of the circle around it.
    pub radius: f64,
    /// Its length along the axis.
    pub height: f64,
    pub kind: Kind,
}

impl Round {
    /// The same as seen from around `frame`, in which it is.
    pub fn placed(&self, frame: &Frame<f64>) -> Self {
        let center = frame.point_to_parent(self.center);
        Self { center, axis: frame.rotation * self.axis, ..*self }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Kind {
    /// Flat, with some blades. Those of a propeller are not in one plane, which tells the
    /// way in which it turns: above zero against the clock, seen from where its thrust
    /// points to. This is the slope of the blades, or zero if they are level.
    Blades { count: u32, slope: f64 },
    /// Round everywhere, as seen along the axis.
    Drum,
}

/// Looks for an axis. The shape must be alike all around, so a hub with one blade is
/// nothing.
pub(super) fn round(surface: &Surface) -> Option<Round> {
    let (center, axes) = main_axes(surface)?;
    let samples = samples(surface)?;
    let nearest = Nearest::new(surface);
    let found = axes.iter().filter_map(|axis| about(surface, &samples, &nearest, center, *axis));
    // Of several, the one across the flat side.
    found.min_by(|a, b| (a.height / a.radius).total_cmp(&(b.height / b.radius)))
}

/// What a shape would be if it was a propeller that is not alike all around: across its
/// thinnest side, around the middle of its surface.
pub(super) fn flat(surface: &Surface) -> Option<Round> {
    let (center, axes) = main_axes(surface)?;
    let extent = |axis: &Vector| {
        let places = surface.points.iter().map(|point| axis.dot(*point - center));
        let (low, high) =
            places.fold((0.0_f64, 0.0_f64), |(low, high), own| (low.min(own), high.max(own)));
        (high - low, f64::midpoint(low, high))
    };
    let axis = *axes.iter().min_by(|a, b| extent(a).0.total_cmp(&extent(b).0))?;
    let (height, middle) = extent(&axis);
    let radius = surface.points.iter().map(|point| axis.cross(*point - center).norm());
    let radius = radius.fold(0.0, f64::max);
    let center = center + axis * middle;
    let kind = Kind::Blades { count: 0, slope: 0.0 };
    (radius > 0.0).then_some(Round { center, axis, radius, height, kind })
}

/// The middle of a surface and its main axes. Whatever looks the same after a turn has the
/// axis of that turn as one of them.
fn main_axes(surface: &Surface) -> Option<(Vector, [Vector; 3])> {
    let corner = |index: u32| surface.points.get(index as usize).copied();
    // Near its middle, to lose no digits.
    let from = *surface.points.first()?;
    let (mut area, mut moment, mut spread) = (0.0, Vector::ZERO, SymMat3::ZERO);
    for [a, b, c] in &surface.triangles {
        let [a, b, c] = [corner(*a)? - from, corner(*b)? - from, corner(*c)? - from];
        let own = (b - a).cross(c - a).norm();
        let sum = a + b + c;
        area += own;
        moment += sum * (own / 3.0);
        // The exact integral over the triangle.
        for point in [a, b, c, sum] {
            spread += SymMat3::outer(point) * (own / 12.0);
        }
    }
    let center = moment * (1.0 / area);
    let (sizes, axes) = (spread * (1.0 / area) - SymMat3::outer(center)).eigen();
    let axes = axes.transpose();
    let axes = [axes.x, axes.y, axes.z];
    let is_usable = |axis: &Vector| axis.is_finite() && (axis.norm() - 1.0).abs() < 1e-6;
    (sizes.is_finite() && axes.iter().all(is_usable)).then_some((from + center, axes))
}

fn about(
    surface: &Surface,
    samples: &[Vector],
    nearest: &Nearest,
    mean: Vector,
    axis: Vector,
) -> Option<Round> {
    let axes = crate::collision::axes_with(axis);
    let own = |point: Vector| axes.transpose_mul(point - mean);

    let mut reach = [0.0_f64; SECTORS];
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for point in &surface.points {
        let Vec3 { x, y, z } = own(*point);
        (low, high) = (low.min(z), high.max(z));
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            clippy::cast_precision_loss,
            reason = "from 0 to the number of sectors"
        )]
        let sector = ((y.atan2(x) / std::f64::consts::TAU + 0.5) * SECTORS as f64) as usize;
        let sector = &mut reach[sector.min(SECTORS - 1)];
        *sector = sector.max(f64::hypot(x, y));
    }
    let radius = reach.iter().copied().fold(0.0, f64::max);
    let height = high - low;
    if !(radius > 0.0 && height.is_finite()) {
        return None;
    }
    let wide = reach.iter().filter(|own| **own > 0.93 * radius).count();
    let round = Round {
        center: mean + axis * f64::midpoint(low, high),
        axis,
        radius,
        height,
        kind: Kind::Drum,
    };
    if wide >= SECTORS - 2 {
        return Some(round);
    }
    if height > 0.6 * radius || wide > SECTORS / 2 {
        return None;
    }
    // How far the shape is from itself after a turn.
    let is_alike = |count: u32| {
        let angle = std::f64::consts::TAU / f64::from(count);
        let (s, c) = angle.sin_cos();
        let turn = Mat3::from_rows(
            Vector::new(c, -s, 0.0),
            Vector::new(s, c, 0.0),
            Vector::new(0.0, 0.0, 1.0),
        );
        let gaps = samples.iter().map(|point| {
            let gap = nearest.distance(mean + axes * (turn * own(*point)));
            gap * gap
        });
        gaps.sum::<f64>() < (0.02 * radius).powi(2) * f64::from(SAMPLES)
    };
    let count = (2..=BLADES).rev().find(|count| is_alike(*count))?;
    let slope = slope(samples.iter().map(|point| own(*point)), radius, count);
    Some(Round { kind: Kind::Blades { count, slope }, ..round })
}

/// How much the blades rise against the clock, in the outer half of the radius.
fn slope(samples: impl Iterator<Item = Vector>, radius: f64, count: u32) -> f64 {
    let outer: Vec<Vector> = samples
        .filter(|point| (0.5..0.9).contains(&(f64::hypot(point.x, point.y) / radius)))
        .collect();
    // Turned on each other, all blades are one. Its middle is found on a circle.
    let blades = f64::from(count);
    let angle = |point: &Vector| point.y.atan2(point.x) * blades;
    let (s, c) = outer.iter().fold((0.0, 0.0), |(s, c), own| {
        let (own_s, own_c) = angle(own).sin_cos();
        (s + own_s, c + own_c)
    });
    let middle = s.atan2(c);
    let places: Vec<(f64, f64, f64)> = outer
        .iter()
        .map(|own| {
            let turn = std::f64::consts::TAU;
            let away = (angle(own) - middle + 1.5 * turn).rem_euclid(turn) - 0.5 * turn;
            let distance = f64::hypot(own.x, own.y);
            (away / blades * distance, distance, own.z)
        })
        .collect();
    // The height as a plane over the way around and the way out, because blades also rise
    // to their tips.
    #[allow(clippy::cast_precision_loss, reason = "a few hundred")]
    let share = 1.0 / places.len().max(1) as f64;
    let mean = places.iter().fold([0.0; 3], |sum, own| {
        [sum[0] + own.0 * share, sum[1] + own.1 * share, sum[2] + own.2 * share]
    });
    let [mut tt, mut tr, mut rr, mut tz, mut rz] = [0.0; 5];
    for (t, r, z) in places {
        let (t, r, z) = (t - mean[0], r - mean[1], z - mean[2]);
        tt += t * t;
        tr += t * r;
        rr += r * r;
        tz += t * z;
        rz += r * z;
    }
    let slope = (tz * rr - rz * tr) / (tt * rr - tr * tr);
    if slope.is_finite() { slope } else { 0.0 }
}

/// Points spread evenly over the surface, always the same ones.
fn samples(surface: &Surface) -> Option<Vec<Vector>> {
    let mut sum = 0.0;
    let mut areas = Vec::with_capacity(surface.triangles.len());
    let corner = |index: u32| surface.points.get(index as usize).copied();
    for [a, b, c] in &surface.triangles {
        let [a, b, c] = [corner(*a)?, corner(*b)?, corner(*c)?];
        sum += (b - a).cross(c - a).norm();
        areas.push(sum);
    }
    if !(sum > 0.0 && f64::is_finite(sum)) {
        return None;
    }
    let points = (0..SAMPLES).filter_map(|number| {
        let place = (f64::from(number) + 0.5) / f64::from(SAMPLES);
        let index = areas.partition_point(|own| *own < place * sum);
        let [a, b, c] = surface.triangles.get(index)?.map(corner);
        // Steps of the golden ratio and of the root of two never repeat.
        let u = (f64::from(number) * 0.618_033_988_749_895).fract();
        let v = (f64::from(number) * std::f64::consts::SQRT_2).fract();
        let (u, v) = if u + v > 1.0 { (1.0 - u, 1.0 - v) } else { (u, v) };
        let a = a?;
        Some(a + (b? - a) * u + (c? - a) * v)
    });
    Some(points.collect())
}
