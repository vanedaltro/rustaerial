//! The way of a tendon around one sphere or cylinder.
//!
//! Adapted from `mju_wrap` and what it calls in `engine_util_misc.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md. In 32 bit, two of its tolerances are a little wider, because its numbers are
//! smaller than the rounding there.

use rustaerial_math::{Frame, MINIMUM, Real, Vec3};
use rustaerial_model::Drum;

/// A point in the plane in which the way goes round.
pub(super) type Point<T> = [T; 2];

/// Where a tendon touches what it goes around, and how long it is between.
#[derive(Clone, Copy, Debug)]
pub(super) struct Wrap<T> {
    pub points: [Vec3<T>; 2],
    pub length: T,
}

/// The same in the plane of the circle.
struct Arc<T> {
    points: [Point<T>; 2],
    length: T,
}

pub(super) fn cross<T: Real>(a: Point<T>, b: Point<T>) -> T {
    a[0] * b[1] - a[1] * b[0]
}

pub(super) fn dot<T: Real>(a: Point<T>, b: Point<T>) -> T {
    a[0] * b[0] + a[1] * b[1]
}

pub(super) fn minus<T: Real>(a: Point<T>, b: Point<T>) -> Point<T> {
    [a[0] - b[0], a[1] - b[1]]
}

pub(super) fn norm<T: Real>(a: Point<T>) -> T {
    dot(a, a).sqrt()
}

/// The angle from `a` to `b`, from -pi to pi.
pub(super) fn angle<T: Real>(a: Point<T>, b: Point<T>) -> T {
    cross(a, b).atan2(dot(a, b))
}

pub(super) fn arc_sine<T: Real>(x: T) -> T {
    let rest = (T::ONE - x) * (T::ONE + x);
    x.atan2(if rest > T::ZERO { rest.sqrt() } else { T::ZERO })
}

/// A direction of length one, or along x for a vector that is almost zero, as
/// `mju_normalize` gives it.
pub(super) fn direction<T: Real>(a: Point<T>) -> Point<T> {
    let length = norm(a);
    if length < T::from_f64(MINIMUM) {
        return [T::ONE, T::ZERO];
    }
    [a[0] / length, a[1] / length]
}

/// The way between two places around a sphere or cylinder. `None` if the straight line is right.
/// All points are in the world. `side` is a place on the side on which the tendon goes.
pub(super) fn around<T: Real>(
    ends: [Vec3<T>; 2],
    place: &Frame<T>,
    radius: T,
    drum: Drum,
    side: Option<Vec3<T>>,
) -> Option<Wrap<T>> {
    let least = T::from_f64(MINIMUM);
    let [from, to] = ends.map(|end| place.point_to_child(end));
    if from.norm() < least || to.norm() < least {
        return None;
    }
    // The axes of the plane.
    let [first, second] = match drum {
        Drum::Sphere => plane_through(from, to),
        Drum::Cylinder => {
            [Vec3::new(T::ONE, T::ZERO, T::ZERO), Vec3::new(T::ZERO, T::ONE, T::ZERO)]
        }
    };
    let flat = |point: Vec3<T>| [point.dot(first), point.dot(second)];
    let flat_ends = [flat(from), flat(to)];
    let side = side.map(|side| place.point_to_child(side));
    let arc = match side {
        Some(side) if side.dot(side) < radius * radius => inside(flat_ends, radius),
        Some(side) => {
            let side = direction(flat(side));
            outside(flat_ends, Some([side[0] * radius, side[1] * radius]), radius)
        }
        None => outside(flat_ends, None, radius),
    }?;

    let mut points = arc.points.map(|[x, y]| first * x + second * y);
    let mut length = arc.length;
    if drum == Drum::Cylinder {
        // Along the axis it goes on evenly.
        let [before, after] = [0, 1].map(|end| norm(minus(flat_ends[end], arc.points[end])));
        let all = before + length + after;
        let rise = to.z - from.z;
        points[0].z = from.z + rise * before / all;
        points[1].z = from.z + rise * (before + length) / all;
        let height = points[1].z - points[0].z;
        length = (length * length + height * height).sqrt();
    }
    Some(Wrap { points: points.map(|point| place.point_to_parent(point)), length })
}

/// The axes of the plane through the centre of a sphere and two points.
fn plane_through<T: Real>(from: Vec3<T>, to: Vec3<T>) -> [Vec3<T>; 2] {
    let first = from * (T::ONE / from.norm());
    let mut normal = from.cross(to);
    let mut length = normal.norm();
    if length < T::from_f64(MINIMUM) {
        // They are on one line with the centre, so that any plane through it will do.
        let Vec3 { x, y, z } = first;
        let (one, zero) = (T::ONE, T::ZERO);
        let other = if y.abs() > x.abs() && y.abs() > z.abs() {
            Vec3::new(one, zero, one)
        } else if z.abs() > x.abs() && z.abs() > y.abs() {
            Vec3::new(one, one, zero)
        } else {
            Vec3::new(zero, one, one)
        };
        normal = first.cross(other);
        length = normal.norm();
    }
    let second = (normal * (T::ONE / length)).cross(first);
    [first, second * (T::ONE / second.norm())]
}

/// The square of the distance from a point to a straight piece.
pub(super) fn square_distance<T: Real>(point: Point<T>, [a, b]: [Point<T>; 2]) -> T {
    let (way, from) = (minus(b, a), minus(point, a));
    let square = dot(way, way);
    let share = if square > T::ZERO { dot(from, way) / square } else { T::ZERO };
    let share = share.select_less(T::ZERO, T::ZERO, share);
    let share = T::ONE.select_less(share, T::ONE, share);
    let apart = minus(from, [way[0] * share, way[1] * share]);
    dot(apart, apart)
}

/// Whether the line from `a` to `b` crosses that from `c` to `d`.
fn do_cross<T: Real>([a, b]: [Point<T>; 2], [c, d]: [Point<T>; 2]) -> bool {
    let (u, v) = (minus(b, a), minus(d, c));
    let size = cross(u, v);
    if size.abs() < T::from_f64(MINIMUM) {
        return false;
    }
    let sign = if size > T::ZERO { T::ONE } else { -T::ONE };
    let (start, end) = (minus(a, c), minus(b, d));
    let is_within =
        |line: Point<T>| cross(line, start) * sign >= T::ZERO && cross(line, end) * sign < T::ZERO;
    is_within(v) && is_within(u)
}

/// The points where lines from both ends touch a circle about the origin. `turn` is 1 or -1 and
/// says on which side they pass it. Both ends must be outside.
fn touching<T: Real>(ends: [Point<T>; 2], radius: T, turn: T) -> [Point<T>; 2] {
    let touch = |[x, y]: Point<T>, turn: T| {
        let square = x * x + y * y;
        let inner = radius * radius;
        let along = turn * radius * (square - inner).sqrt();
        [(x * inner + along * y) / square, (y * inner - along * x) / square]
    };
    [touch(ends[0], turn), touch(ends[1], -turn)]
}

/// The way around a circle about the origin.
fn outside<T: Real>(ends: [Point<T>; 2], side: Option<Point<T>>, radius: T) -> Option<Arc<T>> {
    let (least, zero, one) = (T::from_f64(MINIMUM), T::ZERO, T::ONE);
    let square = radius * radius;
    if ends.iter().any(|end| dot(*end, *end) < square) || radius < least {
        return None;
    }
    let way = minus(ends[1], ends[0]);
    let distance = dot(way, way);
    if distance < least {
        return None;
    }
    let is_clear = square_distance([T::ZERO; 2], ends) > square;

    if let Some(side) = side {
        // It can be pulled tight from the way through the place on its side. So it turns as much
        // about the centre as that one.
        let wound = angle(ends[0], side) + angle(side, ends[1]);
        if is_clear && (wound - angle(ends[0], ends[1])).abs() < T::PI {
            return None;
        }
        let points = touching(ends, radius, if wound > zero { -one } else { one });
        if do_cross([ends[0], points[0]], [ends[1], points[1]]) {
            return None;
        }
        let arc = wound - angle(ends[0], points[0]) - angle(points[1], ends[1]);
        return Some(Arc { points, length: radius * arc.abs() });
    }
    if is_clear {
        return None;
    }
    // The shorter of both ways.
    let ways = [one, -one].map(|turn| {
        let points = touching(ends, radius, turn);
        let apart = minus(points[0], points[1]);
        let is_crossed = do_cross([ends[0], points[0]], [ends[1], points[1]]);
        (points, turn, is_crossed, dot(apart, apart))
    });
    let [first, second] = &ways;
    let (points, turn, is_crossed, _) = match (first.2, second.2) {
        (false, true) => first,
        (true, _) => second,
        (false, false) => {
            if first.3 < second.3 {
                first
            } else {
                second
            }
        }
    };
    if *is_crossed {
        return None;
    }
    let turned = cross(points[1], points[0]);
    let mut arc = turned.abs().atan2(dot(points[0], points[1]));
    // For a way that only just touches, the sign is that of the rounding.
    let nothing = wider(64.0);
    if arc > nothing && turned * *turn < zero {
        arc = T::TWO * T::PI - arc;
    }
    Some(Arc { points: *points, length: radius * arc })
}

/// MuJoCo's tolerance of 1e-6, or this many times the rounding if that is more.
fn wider<T: Real>(roundings: f64) -> T {
    let (own, rounding) = (T::from_f64(1e-6), T::from_f64(roundings) * T::EPSILON);
    own.select_less(rounding, rounding, own)
}

/// The way through the inside of a circle about the origin: it touches it in one point.
fn inside<T: Real>(ends: [Point<T>; 2], radius: T) -> Option<Arc<T>> {
    let (least, zero, one) = (T::from_f64(MINIMUM), T::ZERO, T::ONE);
    let lengths = ends.map(norm);
    if lengths.iter().any(|length| *length <= radius || *length < least) || radius < least {
        return None;
    }
    let way = minus(ends[1], ends[0]);
    let distance = dot(way, way);
    if distance > least {
        let share = -dot(way, ends[0]) / distance;
        let nearest = [ends[0][0] + way[0] * share, ends[0][1] + way[1] * share];
        if share > zero && share < one && norm(nearest) <= radius {
            return None;
        }
    }
    let at = |[x, y]: Point<T>| Some(Arc { points: [[x * radius, y * radius]; 2], length: zero });
    // Where it touches if there is no solution.
    let middle =
        direction([(ends[0][0] + ends[1][0]) * T::HALF, (ends[0][1] + ends[1][1]) * T::HALF]);

    // The angles that both parts have with the circle are the same there:
    // asin(a z) + asin(b z) - 2 asin(z) + gap = 0.
    let [a, b] = lengths.map(|length| radius / length);
    let cosine = (lengths[0] * lengths[0] + lengths[1] * lengths[1] - distance)
        / (T::TWO * lengths[0] * lengths[1]);
    if cosine < least - one {
        return None;
    } else if cosine > one - least {
        return at(middle);
    }
    let gap = ((one - cosine) * (one + cosine)).sqrt().atan2(cosine);
    let error = |angle: T| {
        let z = angle.sin_cos().0;
        arc_sine(a * z) + arc_sine(b * z) - T::TWO * angle + gap
    };
    let tolerance = wider(16.0);
    let mut angle = T::HALF * T::PI;
    let mut left = error(angle);
    if left > zero {
        return at(middle);
    }
    let mut steps = 0;
    while left.abs() > tolerance {
        let (z, cosine) = angle.sin_cos();
        let slope = |ratio: T| {
            let rest = (one - z * z * ratio * ratio).sqrt();
            ratio / rest.select_less(least, least, rest)
        };
        let change = cosine * (slope(a) + slope(b)) - T::TWO;
        let next = angle - left / change;
        // None of this happens, except for numbers that are not finite.
        let goes_on = change <= -least && next <= angle && steps < 20;
        if !goes_on {
            return at(middle);
        }
        angle = next;
        left = error(angle);
        if left > tolerance {
            return at(middle);
        }
        steps += 1;
    }
    let (from, ratio) = if cross(ends[0], ends[1]) > zero { (ends[0], a) } else { (ends[1], b) };
    let (sine, cosine) = (angle - arc_sine(ratio * angle.sin_cos().0)).sin_cos();
    let [x, y] = direction(from);
    at([cosine * x - sine * y, sine * x + cosine * y])
}
