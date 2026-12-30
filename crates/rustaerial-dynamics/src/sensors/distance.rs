//! The distance between two things that have one or more shapes.

use rustaerial_math::Real;
use rustaerial_model::{BodyMotion, Model, SensorObject, Shape};

use crate::collision::Placed;
use crate::collision::distance::{Gap, Memory, between};

/// Where two things are the nearest, or none if that is not nearer than `reach`.
pub(super) fn nearest<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    [first, second]: [SensorObject; 2],
    mut reach: T,
    memory: &mut Memory<T>,
) -> Option<Gap<T>> {
    let place = |shape| Placed { shape, pose: bodies[shape.body].pose * shape.frame };
    let mut nearest = None;
    for one in shapes(model, first) {
        let first = place(one);
        for other in shapes(model, second) {
            // Things can overlap in what they have, but a shape has no distance to itself.
            if std::ptr::eq(one, other) {
                continue;
            }
            let second = place(other);
            if let Some(gap) = between(model, [&first, &second], reach, memory) {
                reach = gap.distance;
                nearest = Some(gap);
            }
        }
    }
    nearest
}

fn shapes<T: Real>(model: &Model<T>, object: SensorObject) -> impl Iterator<Item = &Shape<T>> {
    let shapes = model.shapes();
    let (some, bodies) = match object {
        SensorObject::Anything => (shapes, 0..usize::MAX),
        SensorObject::Shape(shape) => (&shapes[shape..=shape], 0..usize::MAX),
        SensorObject::Bodies(first, end) => (shapes, first..end),
        SensorObject::Zone(zone) => (&model.zones()[zone..=zone], 0..usize::MAX),
    };
    some.iter().filter(move |shape| bodies.contains(&shape.body))
}
