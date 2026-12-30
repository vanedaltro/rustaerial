//! Points between spheres, capsules, and spheres and cylinders.
//!
//! Adapted from `engine_collision_primitive.c` and the function `mjc_segWeights` in
//! `engine_util_misc.c` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{Real, Vec3};

use super::{Placed, Point, Points};

/// A sphere around a point.
#[derive(Clone, Copy)]
struct Ball<T> {
    center: Vec3<T>,
    radius: T,
}

/// Adds the point between two spheres. `otherwise` is the normal for spheres with the
/// same centre, for which every direction is as good.
fn balls<T: Real>(first: Ball<T>, second: Ball<T>, otherwise: Vec3<T>, points: &mut Points<T>) {
    let between = second.center - first.center;
    let length = between.norm();
    let normal = if length > T::from_f64(1e-15) { between * (T::ONE / length) } else { otherwise };
    let distance = length - first.radius - second.radius;
    points.push(Point {
        position: first.center + normal * (first.radius + distance * T::HALF),
        normal,
        distance,
        tangent: Vec3::ZERO,
    });
}

/// A direction that is square to both z axes, or x if these are parallel.
fn square_to_both<T: Real>(first: &Placed<'_, T>, second: &Placed<'_, T>) -> Vec3<T> {
    let cross = first.pose.axis_z().cross(second.pose.axis_z());
    let length = cross.norm();
    if length > T::from_f64(1e-15) {
        cross * (T::ONE / length)
    } else {
        Vec3::new(T::ONE, T::ZERO, T::ZERO)
    }
}

pub(super) fn sphere_and_sphere<T: Real>(
    first: &Placed<'_, T>,
    second: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let [a, b] = [first, second]
        .map(|sphere| Ball { center: sphere.pose.position, radius: sphere.shape.size.x });
    balls(a, b, square_to_both(first, second), points);
}

pub(super) fn sphere_and_capsule<T: Real>(
    sphere: &Placed<'_, T>,
    capsule: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let (axis, length) = (capsule.pose.axis_z(), capsule.shape.size.y);
    let along = axis.dot(sphere.pose.position - capsule.pose.position);
    let nearest = capsule.pose.position + axis * clamp(along, -length, length);
    let first = Ball { center: sphere.pose.position, radius: sphere.shape.size.x };
    let second = Ball { center: nearest, radius: capsule.shape.size.x };
    balls(first, second, square_to_both(sphere, capsule), points);
}

pub(super) fn sphere_and_cylinder<T: Real>(
    sphere: &Placed<'_, T>,
    cylinder: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let (center, axis) = (cylinder.pose.position, cylinder.pose.axis_z());
    let Vec3 { x: radius, y: half_length, .. } = cylinder.shape.size;
    let between = sphere.pose.position - center;
    let along = axis.dot(between);
    let sideways = between - axis * along;
    let distance = sideways.norm();
    let up = if along > T::ZERO { T::ONE } else { -T::ONE };

    let (over_end, beside) = (distance < radius, along.abs() < half_length);
    // Inside, the nearer surface counts.
    let end_is_nearer = half_length - along.abs() < radius - distance;
    let ball = Ball { center: sphere.pose.position, radius: sphere.shape.size.x };
    if over_end && (!beside || end_is_nearer) {
        let distance = along.abs() - half_length - ball.radius;
        let normal = axis * -up;
        points.push(Point {
            position: ball.center + normal * (ball.radius + distance * T::HALF),
            normal,
            distance,
            tangent: Vec3::ZERO,
        });
    } else if beside {
        let side = Ball { center: center + axis * along, radius };
        balls(ball, side, square_to_both(sphere, cylinder), points);
    } else {
        // Not zero, because the centre is not over the end.
        let rim = sideways * (radius / distance) + axis * (up * half_length);
        let rim = Ball { center: center + rim, radius: T::ZERO };
        balls(ball, rim, axis * -up, points);
    }
}

pub(super) fn capsule_and_capsule<T: Real>(
    first: &Placed<'_, T>,
    second: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let otherwise = square_to_both(first, second);
    // Both begin at the lower end.
    let [ab, cd] =
        [first, second].map(|capsule| capsule.pose.axis_z() * (capsule.shape.size.y * T::TWO));
    let [a, c] =
        [(first, ab), (second, cd)].map(|(capsule, along)| capsule.pose.position - along * T::HALF);
    let mut add = |[s, t]: [T; 2]| {
        let first = Ball { center: a + ab * s, radius: first.shape.size.x };
        let second = Ball { center: c + cd * t, radius: second.shape.size.x };
        balls(first, second, otherwise, points);
    };

    let ca = a - c;
    let (abab, cdcd, abcd) = (ab.dot(ab), cd.dot(cd), ab.dot(cd));
    let (abca, cdca) = (ab.dot(ca), cd.dot(ca));
    // For a point of one of them, the nearest of the other. Capsules have a length.
    let on_first = |t: T| clamp((abcd * t - abca) / abab, T::ZERO, T::ONE);
    let nearest = |s: T| {
        let t = (abcd * s + cdca) / cdcd;
        if t < T::ZERO {
            [on_first(T::ZERO), T::ZERO]
        } else if t > T::ONE {
            [on_first(T::ONE), T::ONE]
        } else {
            [s, t]
        }
    };
    let cross = ab.cross(cd);
    let square = cross.dot(cross);
    // The square of the sine of 0.006 degrees, below which they count as parallel. Then
    // they touch at both ends of the part that is side by side.
    if square > T::from_f64(1e-8) * abab * cdcd {
        let s = cross.dot(cd.cross(ca)) / square;
        add(nearest(clamp(s, T::ZERO, T::ONE)));
    } else {
        add(nearest(T::ZERO));
        add(nearest(T::ONE));
    }
}

/// The nearest number from `low` to `high`.
#[inline]
pub(super) fn clamp<T: Real>(value: T, low: T, high: T) -> T {
    if value < low {
        low
    } else if value > high {
        high
    } else {
        value
    }
}
