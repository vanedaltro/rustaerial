//! The quick test with the boxes around two shapes.

use rustaerial_math::{Mat3, Real, Vec3};
use rustaerial_model::Form;

use super::Placed;

/// Whether the boxes around two shapes are farther apart than `reach`. If this says no,
/// they can still be.
///
/// A box is on one side of a plane if its middle is farther away than the sum of its
/// half lengths along the normal. Two boxes are apart if one of their faces has the
/// other box on its other side. Between two edges they can be apart too, but to test
/// that takes longer than it saves.
pub(super) fn are_boxes_apart<T: Real>(
    first: &Placed<'_, T>,
    second: &Placed<'_, T>,
    reach: T,
) -> bool {
    let middle = |placed: &Placed<'_, T>| placed.pose.point_to_parent(placed.shape.box_center);
    let between = middle(second) - middle(first);
    if first.shape.form == Form::Plane {
        let normal = first.pose.axis_z();
        return normal.dot(between) - extent(second, normal) > reach;
    }
    // The sphere around a sphere says more than its box.
    [first, second].into_iter().filter(|placed| placed.shape.form != Form::Sphere).any(|placed| {
        let Mat3 { x, y, z } = placed.pose.rotation.transpose();
        [x, y, z].into_iter().any(|axis| {
            axis.dot(between).abs() - extent(first, axis) - extent(second, axis) > reach
        })
    })
}

/// How far a box goes from its middle along a direction.
pub(super) fn extent<T: Real>(placed: &Placed<'_, T>, direction: Vec3<T>) -> T {
    let Vec3 { x, y, z } = placed.pose.rotation.transpose_mul(direction);
    let half = placed.shape.box_half_lengths;
    x.abs() * half.x + y.abs() * half.y + z.abs() * half.z
}
