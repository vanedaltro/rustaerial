//! Points between boxes, and between boxes and spheres or capsules.
//!
//! Adapted from `engine_collision_box.c` of MuJoCo 4.2.0, see THIRD-PARTY.md. Its part
//! about capsules is by Svetoslav Kolev.

use rustaerial_math::{Mat3, Real, Vec3};

use super::faces::{Memory, cut};
use super::round::clamp;
use super::{Placed, Point, Points};

pub(super) fn sphere_and_box<T: Real>(
    sphere: &Placed<'_, T>,
    cuboid: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let center = cuboid.pose.point_to_child(sphere.pose.position);
    ball_and_box(center, sphere.shape.size.x, cuboid, T::ZERO, Vec3::ZERO, points);
}

/// A sphere, with its centre in the axes of the box. The point is then moved by `shift`
/// against `out`, both in the axes of the box too, see [`capsule_and_box`].
fn ball_and_box<T: Real>(
    center: Vec3<T>,
    radius: T,
    cuboid: &Placed<'_, T>,
    shift: T,
    out: Vec3<T>,
    points: &mut Points<T>,
) {
    let half = cuboid.shape.size;
    let nearest = Vec3::new(
        clamp(center.x, -half.x, half.x),
        clamp(center.y, -half.y, half.y),
        clamp(center.z, -half.z, half.z),
    );
    let between = nearest - center;
    let length = between.norm();
    // The normal from the sphere to the box, and how far its centre is outside.
    let (normal, height) = if length > T::from_f64(1e-15) {
        (between * (T::ONE / length), length)
    } else {
        let mut best = (0, half.x - center.x.abs());
        let (half, center) = (half.to_array(), center.to_array());
        for axis in 1..3 {
            let depth = half[axis] - center[axis].abs();
            if depth < best.1 {
                best = (axis, depth);
            }
        }
        let (axis, depth) = best;
        let mut normal = [T::ZERO; 3];
        normal[axis] = if center[axis] > T::ZERO { -T::ONE } else { T::ONE };
        (Vec3::from_array(normal), -depth)
    };
    let distance = height - radius;
    let position = center + normal * (radius + distance * T::HALF) - out * (shift * T::HALF);
    points.push(Point {
        position: cuboid.pose.point_to_parent(position),
        normal: cuboid.pose.rotation * normal,
        distance: distance - shift,
        tangent: Vec3::ZERO,
    });
}

/// Finds the point of the axis of the capsule that is nearest to the box, and maybe a
/// second one at the other end of the part that is beside the box. Around both it is a
/// sphere.
pub(super) fn capsule_and_box<T: Real>(
    capsule: &Placed<'_, T>,
    cuboid: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let Vec3 { x: radius, y: half_length, .. } = capsule.shape.size;
    let mut center = cuboid.pose.point_to_child(capsule.pose.position);
    let axis = cuboid.pose.rotation.transpose_mul(capsule.pose.axis_z());
    // If the axis goes through the box, the capsule is first moved out on the shortest
    // way, until it only touches.
    let (depth, out) = depth_of_line(center, axis, half_length, cuboid.shape.size);
    let shift = if depth > T::ZERO { depth + radius } else { T::ZERO };
    center += out * shift;

    let along = axis * half_length;
    let [first, second] = nearest_of_line(center, along, axis, cuboid.shape.size);
    for part in [first, second].into_iter().flatten() {
        ball_and_box(center + along * part, radius, cuboid, shift, out, points);
    }
}

/// How deep a line is in a box, not above zero if it is outside, and the direction of the
/// shortest way out. The line goes from `center - axis * length` to `center + axis * length`.
fn depth_of_line<T: Real>(
    center: Vec3<T>,
    axis: Vec3<T>,
    length: T,
    half: Vec3<T>,
) -> (T, Vec3<T>) {
    let mut best = (T::from_f64(f64::INFINITY), Vec3::ZERO);
    for index in 0..6 {
        let mut unit = [T::ZERO; 3];
        unit[index % 3] = T::ONE;
        let mut normal = Vec3::from_array(unit);
        if index >= 3 {
            normal = normal.cross(axis);
            let length = normal.norm();
            if length < T::from_f64(1e-15) {
                continue;
            }
            normal = normal * (T::ONE / length);
        }
        let height = normal.dot(center);
        let Vec3 { x, y, z } = normal.component_mul(half);
        let depth = x.abs() + y.abs() + z.abs() + length * normal.dot(axis).abs() - height.abs();
        if depth < best.0 {
            best = (depth, if height < T::ZERO { -normal } else { normal });
        }
    }
    best
}

/// What of a box is the nearest to a line.
#[derive(Clone, Copy)]
enum Nearest<T> {
    /// An end of the line is over a face with this axis, or inside.
    Face(Option<usize>),
    /// A corner, by its [`sides`].
    Corner(usize),
    /// The inside of an edge: one of its corners, its axis, and the place on it from -1
    /// to 1.
    Edge(usize, usize, T),
}

/// One bit for each axis along which a vector goes up.
fn sides<T: Real>(vector: [T; 3]) -> usize {
    let bit = |axis: usize| usize::from(vector[axis] > T::ZERO) << axis;
    bit(0) | bit(1) | bit(2)
}

/// The place on a line that is nearest to a box, from -1 to 1, and maybe that of a second
/// point. `along` is half the line, `axis` its direction.
fn nearest_of_line<T: Real>(
    center: Vec3<T>,
    along: Vec3<T>,
    axis: Vec3<T>,
    half: Vec3<T>,
) -> [Option<T>; 2] {
    let square = along.dot(along);
    let [c, a, h] = [center, along, half].map(Vec3::to_array);
    let mut least = T::from_f64(f64::INFINITY);
    let mut best = None;
    for end in [-T::ONE, T::ONE] {
        let (mut outside, mut face, mut distance) = (0, None, T::ZERO);
        for index in 0..3 {
            let tip = c[index] + a[index] * end;
            let beyond = tip.abs() - h[index];
            if beyond > T::ZERO {
                (outside, face) = (outside + 1, Some(index));
                distance += beyond * beyond;
            }
        }
        if outside <= 1 && distance < least {
            (least, best) = (distance, Some((end, Nearest::Face(face))));
        }
    }
    // An edge has to be nearer than an end by more than rounding.
    let rounding = (square + half.dot(half)) * T::EPSILON * T::from_f64(4.0);
    for j in 0..3 {
        // The least square of the distance between two lines, with a place on each.
        let (edge, both) = (h[j] * h[j], h[j] * a[j]);
        let determinant = edge * square - both * both;
        if determinant <= T::EPSILON * T::from_f64(8.0) * edge * square {
            continue;
        }
        let limit = |value: T| clamp(value, -T::ONE, T::ONE);
        for corner in 0..4 {
            let bits = [corner & 1, corner >> 1];
            let others = if j == 0 { [1, 2] } else { [0, 3 - j] };
            let mut between = [T::ZERO; 3];
            between[j] = -c[j];
            for (axis, bit) in others.into_iter().zip(bits) {
                between[axis] = if bit == 1 { h[axis] } else { -h[axis] } - c[axis];
            }
            let on_edge = -h[j] * between[j];
            let on_line = along.dot(Vec3::from_array(between));
            let mut x = (square * on_edge + both * on_line) / determinant;
            let mut part = (edge * on_line + both * on_edge) / determinant;
            // Such a place counts as the corner, even if the next correction leaves it.
            let mut end = (x.abs() >= T::ONE).then_some(x);
            if x.abs() > T::ONE {
                x = limit(x);
                part = (on_line + both * x) / square;
            }
            if part.abs() > T::ONE {
                part = limit(part);
                x = (on_edge + both * part) / edge;
                end = if x.abs() >= T::ONE { Some(x) } else { end };
                x = limit(x);
            }
            let mut way = Vec3::from_array(between) - along * part;
            let mut moved = way.to_array();
            moved[j] += h[j] * x;
            way = Vec3::from_array(moved);
            let distance = way.dot(way);
            if distance < least - rounding {
                let low = bits[0] << others[0] | bits[1] << others[1];
                let nearest = match end {
                    None => Nearest::Edge(low, j, x),
                    Some(end) => Nearest::Corner(low | usize::from(end > T::ZERO) << j),
                };
                (least, best) = (distance, Some((part, nearest)));
            }
        }
    }
    let Some((part, nearest)) = best else { return [None; 2] };
    [Some(part), second_part(part, nearest, center, along, axis, half).map(|more| part + more)]
}

/// How far the second point is from the first on the line: at the other end of the part
/// that is beside the box, if the line is flat enough on it.
fn second_part<T: Real>(
    part: T,
    nearest: Nearest<T>,
    center: Vec3<T>,
    along: Vec3<T>,
    axis: Vec3<T>,
    half: Vec3<T>,
) -> Option<T> {
    let [c, a, axis, h] = [center, along, axis, half].map(Vec3::to_array);
    let least = |a: T, b: T| b.select_less(a, b, a);
    // The part of the line in which it passes the whole box along an axis.
    let across = |axis: usize| T::TWO * h[axis] / a[axis].abs();
    let only_bit = |bits: usize| bits.is_power_of_two().then(|| bits.trailing_zeros() as usize);
    match nearest {
        Nearest::Face(face) => {
            let face = face?;
            // Away from the end that is nearest.
            let sign = -part;
            let mut second = T::TWO;
            for index in (0..3).filter(|&index| index != face) {
                let tip = c[index] + a[index] * part;
                for side in [h[index], -h[index]] {
                    let part = (side - tip) / a[index] * sign;
                    if part > T::ZERO && part < second {
                        second = part;
                    }
                }
            }
            Some(second * sign)
        }
        Nearest::Corner(corner) => {
            // Where the line leaves the corner in the direction of only one edge, or of
            // the face opposite to that edge.
            let relative = sides(a) ^ corner;
            let (edge, sign) = match only_bit(relative) {
                Some(edge) => (edge, T::ONE),
                None => (only_bit(7 - relative)?, -T::ONE),
            };
            let (ahead, behind) = (T::ONE - part * sign, T::ONE + part * sign);
            Some(if T::TWO * axis[edge] * axis[edge] > T::ONE {
                least(ahead, across(edge)) * sign
            } else {
                let [u, v] = [(edge + 1) % 3, (edge + 2) % 3];
                -least(least(behind, across(u)), across(v)) * sign
            })
        }
        Nearest::Edge(corner, edge, place) => {
            let relative = (sides(a) ^ corner) & !(1 << edge);
            only_bit(relative)?;
            // The axis of the two faces of the edge along which the line goes the most.
            let [u, v] = [(edge + 1) % 3, (edge + 2) % 3];
            let over = if axis[u].abs() > axis[v].abs() { u } else { v };
            let is_ahead = relative == 1 << over;
            let sign = if is_ahead { T::ONE } else { -T::ONE };
            let is_up = a[edge] > T::ZERO;
            let left = if is_up == is_ahead { T::ONE - place } else { T::ONE + place };
            let end = h[edge] * left / a[edge].abs();
            Some(least(least(T::ONE - part * sign, across(over)), end) * sign)
        }
    }
}

/// The direction in which two boxes are the farthest apart, or overlap the least.
#[derive(Clone, Copy)]
enum Apart {
    /// The normal of a face: the box, and the axis.
    Face(usize, usize),
    /// Square to an edge of each box.
    Edges(usize, usize),
}

/// One axis of each of both boxes is between them: either the normal of a face, or square
/// to two edges. For a face, all corners of the part of the other box that is over it
/// become points, up to eight.
pub(super) fn box_and_box<T: Real>(
    first: &Placed<'_, T>,
    second: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let boxes = [first, second].map(|cuboid| {
        let Mat3 { x, y, z } = cuboid.pose.rotation.transpose();
        Cuboid { center: cuboid.pose.position, axes: [x, y, z], half: cuboid.shape.size.to_array() }
    });
    let between = boxes[1].center - boxes[0].center;
    let sum = boxes.iter().flat_map(|cuboid| cuboid.half).fold(T::ZERO, |sum, half| sum + half);
    let slack = sum * T::EPSILON * T::from_f64(16.0);
    let separation = |normal: Vec3<T>| {
        normal.dot(between).abs() - boxes[0].extent(normal) - boxes[1].extent(normal)
    };

    let mut best = (T::from_f64(f64::NEG_INFINITY), Apart::Face(0, 0), Vec3::ZERO);
    for (number, cuboid) in boxes.iter().enumerate() {
        for (index, &axis) in cuboid.axes.iter().enumerate() {
            let apart = separation(axis);
            if apart > points.reach() + slack {
                return;
            }
            if apart > best.0 {
                best = (apart, Apart::Face(number, index), axis);
            }
        }
    }
    let face = best;
    for (i, &a) in boxes[0].axes.iter().enumerate() {
        for (j, &b) in boxes[1].axes.iter().enumerate() {
            let cross = a.cross(b);
            let square = cross.dot(cross);
            // Parallel edges have no such direction. The faces say all then.
            if square < T::EPSILON {
                continue;
            }
            let normal = cross * (T::ONE / square.sqrt());
            let apart = separation(normal);
            if apart > points.reach() + slack {
                return;
            }
            // A face is better, because it gives several points.
            if apart - T::from_f64(1e-6) * apart.abs() > best.0 {
                best = (apart, Apart::Edges(i, j), normal);
            }
        }
    }
    // If the edges say nearly the same as the face, the face counts too. Otherwise boxes
    // at rest would change between both from step to step.
    let is_same = best.2.dot(face.2).abs() > T::from_f64(0.99)
        && best.0 < face.0 + T::from_f64(0.05) * face.0.abs();
    match if is_same { face.1 } else { best.1 } {
        Apart::Edges(i, j) => {
            let normal = if best.2.dot(between) < T::ZERO { -best.2 } else { best.2 };
            edge_and_edge(&boxes, [i, j], normal, points);
        }
        Apart::Face(number, axis) => face_and_box(&boxes, number, axis, points),
    }
}

/// A box in the world.
struct Cuboid<T> {
    center: Vec3<T>,
    axes: [Vec3<T>; 3],
    half: [T; 3],
}

impl<T: Real> Cuboid<T> {
    /// How far it goes from its centre along a direction.
    fn extent(&self, direction: Vec3<T>) -> T {
        let along = |axis: usize| self.axes[axis].dot(direction).abs() * self.half[axis];
        along(0) + along(1) + along(2)
    }

    /// The middles of the edges with this axis that are the farthest in a direction. If
    /// the direction is square to a face, both edges of that are.
    fn edges(&self, axis: usize, direction: Vec3<T>) -> [Vec3<T>; 2] {
        let unclear = T::EPSILON.sqrt() * T::from_f64(1.0 / 16.0);
        let mut edges = [self.center; 2];
        let mut is_unclear = false;
        for other in [(axis + 1) % 3, (axis + 2) % 3] {
            let along = self.axes[other].dot(direction);
            let half = self.axes[other] * self.half[other];
            let half = if along < T::ZERO { -half } else { half };
            edges[0] += half;
            // Not both directions can be square.
            let is_square = along.abs() < unclear && !is_unclear;
            edges[1] += if is_square { -half } else { half };
            is_unclear |= is_square;
        }
        edges
    }
}

fn edge_and_edge<T: Real>(
    boxes: &[Cuboid<T>; 2],
    [i, j]: [usize; 2],
    normal: Vec3<T>,
    points: &mut Points<T>,
) {
    let (d, e) = (boxes[0].axes[i], boxes[1].axes[j]);
    let (d_most, e_most) = (boxes[0].half[i], boxes[1].half[j]);
    let cosine = d.dot(e);
    let mut best: Option<(T, Vec3<T>, Vec3<T>)> = None;
    for a in boxes[0].edges(i, normal) {
        for b in boxes[1].edges(j, -normal) {
            // The nearest points of two lines.
            let between = b - a;
            let (on_d, on_e) = (d.dot(between), e.dot(between));
            let s = (on_d - cosine * on_e) / (T::ONE - cosine * cosine);
            let s = clamp(s, -d_most, d_most);
            let t = clamp(cosine * s - on_e, -e_most, e_most);
            let s = clamp(on_d + cosine * t, -d_most, d_most);
            let (a, b) = (a + d * s, b + e * t);
            let square = (b - a).dot(b - a);
            if best.is_none_or(|(least, ..)| square < least) {
                best = Some((square, a, b));
            }
        }
    }
    if let Some((_, a, b)) = best {
        let position = (a + b) * T::HALF;
        points.push(Point { position, normal, distance: normal.dot(b - a), tangent: Vec3::ZERO });
    }
}

/// `number` is the box with the face, and `axis` the normal of that.
fn face_and_box<T: Real>(
    boxes: &[Cuboid<T>; 2],
    number: usize,
    axis: usize,
    points: &mut Points<T>,
) {
    let (own, other) = (&boxes[number], &boxes[1 - number]);
    let up = own.axes[axis];
    let up = if up.dot(other.center - own.center) < T::ZERO { -up } else { up };
    // The face of the other box that looks down the most.
    let slope = |index: usize| other.axes[index].dot(up);
    let down = (1..3).fold(
        0,
        |best, index| {
            if slope(index).abs() > slope(best).abs() { index } else { best }
        },
    );
    let half = |cuboid: &Cuboid<T>, index: usize| cuboid.axes[index] * cuboid.half[index];
    let middle = half(other, down);
    let middle = other.center + if slope(down) > T::ZERO { -middle } else { middle };
    let (u, v) = (half(other, (down + 1) % 3), half(other, (down + 2) % 3));

    let reach = points.reach();
    let Memory { polygon, spare, most, .. } = &mut points.faces;
    polygon.clear();
    polygon.extend([middle + u + v, middle - u + v, middle - u - v, middle + u - v]);
    let (x, y) = ((axis + 1) % 3, (axis + 2) % 3);
    for side in [half(own, x), half(own, y)] {
        cut(polygon, spare, *most, own.center + side, side);
        cut(polygon, spare, *most, own.center - side, -side);
    }

    // A cut through a corner can give the same point twice.
    let same = T::EPSILON * T::from_f64(64.0);
    let same = same * (own.half[x] * own.half[x] + own.half[y] * own.half[y]);
    let normal = if number == 0 { up } else { -up };
    let height = |corner: Vec3<T>| up.dot(corner - own.center) - own.half[axis];
    polygon.retain(|&corner| height(corner) <= reach);
    let count = points.faces.polygon.len();
    for index in 0..count {
        let (corner, before) = points.faces.polygon[..=index]
            .split_last()
            .map_or((Vec3::ZERO, &[][..]), |(corner, before)| (*corner, before));
        let is_near = |other: &Vec3<T>| (*other - corner).dot(*other - corner) < same;
        if before.iter().any(is_near) {
            continue;
        }
        let distance = height(corner);
        points.push(Point {
            position: corner - up * (distance * T::HALF),
            normal,
            distance,
            tangent: Vec3::ZERO,
        });
    }
}
