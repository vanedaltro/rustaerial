//! The distance between two shapes, for sensors.

use rustaerial_math::{Frame, Real, Vec3};
use rustaerial_model::{Form, Model};

use super::convex::{self, Core};
use super::{Placed, epa};

/// Memory for [`between`].
#[derive(Clone, Debug)]
pub(crate) struct Memory<T>(epa::Memory<T>);

impl<T: Real> Memory<T> {
    pub fn new() -> Self {
        Self(epa::Memory::new())
    }
}

/// Where two shapes are the nearest.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Gap<T> {
    /// Below zero if they overlap. Then it is the shortest way out.
    pub distance: T,
    /// A point on the surface of each, in the world.
    pub points: [Vec3<T>; 2],
    /// From the first shape to the second. Length one.
    pub direction: Vec3<T>,
}

/// How far two shapes are apart, or none if that is `reach` or more. Two planes have no
/// distance, and neither has a height field.
///
/// MuJoCo's `mj_geomDistance` takes the nearest of the points at which both would touch.
/// That is the same, but not for shapes that touch at chosen points only.
pub(crate) fn between<T: Real>(
    model: &Model<T>,
    [first, second]: [&Placed<'_, T>; 2],
    reach: T,
    memory: &mut Memory<T>,
) -> Option<Gap<T>> {
    let forms = [first.shape.form, second.shape.form];
    if forms == [Form::Plane; 2] || forms.contains(&Form::HeightField) {
        return None;
    }
    // Small numbers have more digits after the point.
    let origin = second.pose.position;
    let [first, second] = [first, second].map(|placed| {
        let position = placed.pose.position - origin;
        Placed { shape: placed.shape, pose: Frame { position, ..placed.pose } }
    });
    let gap = match forms {
        [Form::Plane, _] => over_plane(model, &first, &second),
        [_, Form::Plane] => {
            let Gap { distance, points: [on_plane, on_shape], direction } =
                over_plane(model, &second, &first);
            Gap { distance, points: [on_shape, on_plane], direction: -direction }
        }
        _ => {
            let cores = [&first, &second].map(|placed| Core::new(model, placed));
            let touch = convex::touch(model, &cores[0], &cores[1], reach, &mut memory.0)?;
            Gap { distance: touch.distance, points: touch.surfaces, direction: touch.normal }
        }
    };
    let points = gap.points.map(|point| point + origin);
    (gap.distance < reach).then_some(Gap { points, ..gap })
}

fn over_plane<T: Real>(model: &Model<T>, plane: &Placed<'_, T>, other: &Placed<'_, T>) -> Gap<T> {
    let normal = plane.pose.axis_z();
    let core = Core::new(model, other);
    let lowest = core.support(-normal) - normal * core.radius;
    let distance = normal.dot(lowest - plane.pose.position);
    Gap { distance, points: [lowest - normal * distance, lowest], direction: normal }
}
