//! Points between a plane and all other shapes.
//!
//! Adapted from `engine_collision_primitive.c` and the function `mjc_PlaneConvex` in
//! `engine_collision_convex.c` of MuJoCo 4.2.0, see THIRD-PARTY.md.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::Model;

use super::convex::Core;
use super::faces::widest_four;
use super::{Placed, Point, Points};

/// The side of a plane that is free.
struct Ground<T> {
    normal: Vec3<T>,
    position: Vec3<T>,
}

impl<T: Real> Ground<T> {
    fn new(plane: &Placed<'_, T>) -> Self {
        Self { normal: plane.pose.axis_z(), position: plane.pose.position }
    }

    fn height(&self, point: Vec3<T>) -> T {
        self.normal.dot(point - self.position)
    }

    /// Adds a point of the surface of a shape.
    fn add(&self, point: Vec3<T>, tangent: Vec3<T>, points: &mut Points<T>) {
        let distance = self.height(point);
        points.push(Point {
            position: point - self.normal * (distance * T::HALF),
            normal: self.normal,
            distance,
            tangent,
        });
    }
}

pub(super) fn plane_and_sphere<T: Real>(
    plane: &Placed<'_, T>,
    sphere: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let ground = Ground::new(plane);
    let lowest = sphere.pose.position - ground.normal * sphere.shape.size.x;
    ground.add(lowest, Vec3::ZERO, points);
}

pub(super) fn plane_and_capsule<T: Real>(
    plane: &Placed<'_, T>,
    capsule: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let ground = Ground::new(plane);
    let (axis, size) = (capsule.pose.axis_z(), capsule.shape.size);
    for end in [size.y, -size.y] {
        let lowest = capsule.pose.position + axis * end - ground.normal * size.x;
        ground.add(lowest, axis, points);
    }
}

/// The lowest point of both ends, and two more of the lower end, so that these make a
/// triangle with equal sides.
pub(super) fn plane_and_cylinder<T: Real>(
    plane: &Placed<'_, T>,
    cylinder: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let ground = Ground::new(plane);
    let Vec3 { x: radius, y: half_length, .. } = cylinder.shape.size;
    let mut axis = cylinder.pose.axis_z();
    if ground.normal.dot(axis) > T::ZERO {
        axis = -axis;
    }
    // The part of the direction down that is square to the axis.
    let down = axis.cross(axis.cross(ground.normal));
    let length = down.norm();
    let down = if length > T::from_f64(1e-15) {
        down * (radius / length)
    } else {
        // It stands on its end, so that every direction is as good.
        cylinder.pose.rotation * Vec3::new(radius, T::ZERO, T::ZERO)
    };
    let end = axis * half_length;
    let center = cylinder.pose.position;
    if ground.height(center + end + down) > points.reach() {
        return;
    }
    ground.add(center + end + down, Vec3::ZERO, points);
    ground.add(center - end + down, Vec3::ZERO, points);
    // Both vectors have a length of their own, and the angle between them is a right one.
    let side = down.cross(axis) * T::from_f64(0.75_f64.sqrt());
    for side in [side, -side] {
        ground.add(center + end + side - down * T::HALF, Vec3::ZERO, points);
    }
}

/// Up to four corners, none of those of the upper side.
pub(super) fn plane_and_box<T: Real>(
    plane: &Placed<'_, T>,
    cuboid: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let ground = Ground::new(plane);
    let size = cuboid.shape.size;
    let mut found = 0;
    for corner in 0..8 {
        let side = |axis: u8, half: T| if corner >> axis & 1 == 1 { half } else { -half };
        let corner = Vec3::new(side(0, size.x), side(1, size.y), side(2, size.z));
        let corner = cuboid.pose.rotation * corner;
        let point = cuboid.pose.position + corner;
        if ground.normal.dot(corner) > T::ZERO || ground.height(point) > points.reach() {
            continue;
        }
        ground.add(point, Vec3::ZERO, points);
        found += 1;
        if found == 4 {
            return;
        }
    }
}

pub(super) fn plane_and_ellipsoid<T: Real>(
    model: &Model<T>,
    plane: &Placed<'_, T>,
    ellipsoid: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let ground = Ground::new(plane);
    let lowest = Core::new(model, ellipsoid).support(-ground.normal);
    ground.add(lowest, Vec3::ZERO, points);
}

/// The lowest corner, and up to three more of the face that looks down the most.
pub(super) fn plane_and_mesh<T: Real>(
    model: &Model<T>,
    plane: &Placed<'_, T>,
    mesh: &Placed<'_, T>,
    points: &mut Points<T>,
) {
    let ground = Ground::new(plane);
    let part = &model.meshes()[mesh.shape.part];
    let vertices = &model.mesh_vertices()[part.vertices.clone()];
    let down = mesh.pose.rotation.transpose_mul(-ground.normal);
    let mut lowest = 0;
    let mut deepest = vertices[0].dot(down);
    for (number, vertex) in vertices.iter().enumerate().skip(1) {
        let depth = vertex.dot(down);
        if depth > deepest {
            (lowest, deepest) = (number, depth);
        }
    }
    let point = |number: u32| mesh.pose.point_to_parent(vertices[number as usize]);
    let lowest_point = mesh.pose.point_to_parent(vertices[lowest]);
    if ground.height(lowest_point) > points.reach() {
        return;
    }
    ground.add(lowest_point, Vec3::ZERO, points);

    let mut best: Option<(T, &[u32], usize)> = None;
    for face in &model.mesh_faces()[part.faces.clone()] {
        let corners = &model.mesh_corners()[face.corners.clone()];
        let Some(at) = corners.iter().position(|&corner| corner as usize == lowest) else {
            continue;
        };
        let slope = face.normal.dot(down);
        if best.is_none_or(|(most, ..)| slope > most) {
            best = Some((slope, corners, at));
        }
    }
    let Some((_, corners, at)) = best else { return };
    let (four, count) = widest_four(corners.len(), at..at + 1, |index| point(corners[index]));
    for &index in four[..count].iter().filter(|&&index| index != at) {
        let corner = point(corners[index]);
        // Not those of the upper side. Files have meshes with their centre of mass here.
        if ground.normal.dot(corner - mesh.pose.position) <= T::ZERO {
            ground.add(corner, Vec3::ZERO, points);
        }
    }
}
