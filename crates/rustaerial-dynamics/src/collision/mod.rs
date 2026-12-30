//! Finds where shapes touch.
//!
//! The model has a list of all pairs that can touch. For each, two quick tests come
//! first: whether the spheres around both shapes are far apart, then whether the boxes
//! are. Only then [`narrow::collide`] looks for the exact points. The quick tests never
//! change a result, they only save time.

mod boxes;
mod convex;
pub(crate) mod distance;
mod epa;
mod faces;
mod gjk;
mod height_field;
mod narrow;
mod plane;
mod point;
mod quick;
mod round;

use rustaerial_math::{Frame, Mat3, Real, Vec3};
use rustaerial_model::{BodyMotion, ConstraintRecord, ContactParameters, Form, Model, Shape};

use point::{Point, Points};

/// A place where two shapes touch or are about to.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Contact<T: Real> {
    /// The two shapes, in [`Model::shape_pairs`].
    pub pair: usize,
    /// The two shapes, in [`Model::shapes`].
    pub shapes: [usize; 2],
    /// The bodies of the two shapes.
    pub bodies: [usize; 2],
    /// The distance between the surfaces, below zero if the shapes overlap.
    pub distance: T,
    /// The middle between the two surfaces, in the world.
    pub position: Vec3<T>,
    /// Turns world axes into the axes of the contact. Its first row is the normal, from
    /// the first shape to the second, the others are the tangents.
    pub frame: Mat3<T>,
    /// The force on the second body in the axes of the contact, along the normal and
    /// both tangents, and then the torque. The first body gets the opposite. Zero if the
    /// contact is not closer than its margin, or if contacts are only detected.
    pub force: [T; 6],
}

impl<T: Real> Contact<T> {
    /// The normal in world axes, from the first shape to the second.
    #[inline]
    #[must_use]
    pub fn normal(&self) -> Vec3<T> {
        self.frame.x
    }

    /// The force on the second body in world axes.
    #[must_use]
    pub fn world_force(&self) -> Vec3<T> {
        let [x, y, z, ..] = self.force;
        self.frame.transpose_mul(Vec3::new(x, y, z))
    }

    /// Whether the shapes are closer than the margin, so that they push each other.
    #[inline]
    #[must_use]
    pub fn is_touching(&self, model: &Model<T>) -> bool {
        self.distance < parameters(model, self.pair).margin
    }
}

/// What holds for the contacts of a pair.
#[inline]
pub(crate) fn parameters<T: Real>(model: &Model<T>, pair: usize) -> &ContactParameters<T> {
    &model.contact_parameters()[model.shape_pairs()[pair].parameters]
}

/// A shape at its place in the world.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Placed<'a, T> {
    pub shape: &'a Shape<T>,
    /// The axes of the shape in the world.
    pub pose: Frame<T>,
}

/// The contacts of one copy, and memory to find them. Empty if nothing in the model can
/// touch.
#[derive(Clone, Debug)]
pub(crate) struct Contacts<T: Real> {
    /// Those of the last calculation, in the order of the pairs.
    pub found: Vec<Contact<T>>,
    /// The most contacts in `found`.
    capacity: usize,
    /// The position of each shape in the world.
    centers: Vec<Vec3<T>>,
    /// The contacts of one pair.
    points: Points<T>,
}

impl<T: Real> Contacts<T> {
    pub fn new(model: &Model<T>) -> Self {
        let shapes = if model.shape_pairs().is_empty() { 0 } else { model.shapes().len() };
        let mut contacts = Self::with_size(shapes, model.contact_capacity());
        if contacts.is_on() {
            contacts.points = Points::new(model);
        }
        contacts
    }

    /// For calculations that do not look for contacts.
    pub fn none() -> Self {
        Self::with_size(0, 0)
    }

    fn with_size(shapes: usize, capacity: usize) -> Self {
        Self {
            found: Vec::with_capacity(capacity),
            capacity,
            centers: vec![Vec3::ZERO; shapes],
            points: Points::none(),
        }
    }

    /// Whether there is anything to look for.
    #[inline]
    pub fn is_on(&self) -> bool {
        !self.centers.is_empty()
    }

    /// Finds the contacts of all pairs, and notes in `record` what the step has to
    /// remember. A touch only counts if this `is_start` of the step.
    pub fn find(
        &mut self,
        model: &Model<T>,
        bodies: &[BodyMotion<T>],
        is_start: bool,
        record: &mut ConstraintRecord,
    ) {
        self.found.clear();
        let mut left_out = 0;
        for (center, shape) in self.centers.iter_mut().zip(model.shapes()) {
            *center = bodies[shape.body].pose.point_to_parent(shape.frame.position);
        }
        for (number, pair) in model.shape_pairs().iter().enumerate() {
            let [a, b] = pair.shapes;
            let shapes = [&model.shapes()[a], &model.shapes()[b]];
            let parameters = &model.contact_parameters()[pair.parameters];
            let reach = parameters.reach();
            let between = self.centers[b] - self.centers[a];
            let rotation =
                |shape: &Shape<T>| bodies[shape.body].pose.rotation * shape.frame.rotation;
            if shapes[0].form == Form::Plane {
                let normal = bodies[shapes[0].body].pose.rotation * shapes[0].frame.axis_z();
                if normal.dot(between) > reach + shapes[1].radius {
                    continue;
                }
            } else {
                let most = shapes[0].radius + shapes[1].radius + reach;
                if most < T::ZERO || between.dot(between) > most * most {
                    continue;
                }
            }
            let [first, second] = [(a, shapes[0]), (b, shapes[1])].map(|(number, shape)| Placed {
                shape,
                pose: Frame { rotation: rotation(shape), position: self.centers[number] },
            });
            if quick::are_boxes_apart(&first, &second, reach) {
                continue;
            }
            self.points.start(reach);
            narrow::collide(model, &first, &second, &mut self.points);
            for point in self.points.iter() {
                let contact = Contact {
                    pair: number,
                    shapes: pair.shapes,
                    bodies: shapes.map(|shape| shape.body),
                    distance: point.distance,
                    position: point.position,
                    frame: point::frame(point.normal, point.tangent),
                    force: [T::ZERO; 6],
                };
                if is_start && point.distance < parameters.margin {
                    record.first_touch.get_or_insert(number);
                }
                left_out += usize::from(!keep(&mut self.found, self.capacity, contact));
            }
        }
        record.left_out = record.left_out.max(left_out);
    }
}

/// Adds a contact. If there are too many, the one that is least deep is left out, and
/// the others stay in their order. Returns whether all are kept.
fn keep<T: Real>(found: &mut Vec<Contact<T>>, capacity: usize, contact: Contact<T>) -> bool {
    if found.len() < capacity {
        found.push(contact);
        return true;
    }
    // The last of several that are equally deep.
    let mut least = None;
    for (index, other) in found.iter().enumerate() {
        if least.is_none_or(|(_, distance)| other.distance >= distance) {
            least = Some((index, other.distance));
        }
    }
    if let Some((index, distance)) = least
        && contact.distance < distance
    {
        found.remove(index);
        found.push(contact);
    }
    false
}

#[cfg(test)]
mod tests;
