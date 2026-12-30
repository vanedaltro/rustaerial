//! What the contacts of a body or shape do.
//!
//! Follows the sensors `touch` and `contact` in `engine_sensor.c` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use rustaerial_math::{Frame, Real, Vec3};
use rustaerial_model::{
    BodyMotion, ContactFields, ContactReading, ContactReduction, Model, SensorObject, Shape,
};

use super::ray::{self, Ray};
use crate::Contact;
use crate::constraint::relative_velocity;

/// The sum of the normal forces on the body of a zone in this zone.
pub(super) fn force_in_zone<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    contacts: &[Contact<T>],
    zone: usize,
) -> T {
    let zone = &model.zones()[zone];
    let pose = place(bodies, zone);
    let mut sum = T::ZERO;
    for contact in contacts {
        let force = contact.force[0];
        if !contact.bodies.contains(&zone.body) || force <= T::ZERO {
            continue;
        }
        // From the surface of the body outwards.
        let is_second = contact.bodies[1] == zone.body;
        let direction = if is_second { -contact.normal() } else { contact.normal() };
        let ray = Ray { origin: contact.position, direction };
        if ray::hit(model, zone, &pose, &ray).is_some() {
            sum += force;
        }
    }
    sum
}

fn place<T: Real>(bodies: &[BodyMotion<T>], zone: &Shape<T>) -> Frame<T> {
    bodies[zone.body].pose * zone.frame
}

/// A contact between the two things of a sensor.
#[derive(Clone, Copy)]
struct Match<'a, T: Real> {
    contact: &'a Contact<T>,
    /// Whether the first thing of the sensor is the second of the contact.
    is_reversed: bool,
}

/// Whether a contact is between two things, and which way round.
fn matches<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    contact: &Contact<T>,
    objects: [SensorObject; 2],
) -> Option<bool> {
    if let SensorObject::Zone(zone) = objects[0] {
        let zone = &model.zones()[zone];
        if !ray::is_inside(model, zone, &place(bodies, zone), contact.position) {
            return None;
        }
    }
    let has = |side: usize, object: SensorObject| match object {
        SensorObject::Anything | SensorObject::Zone(_) => true,
        SensorObject::Shape(shape) => contact.shapes[side] == shape,
        SensorObject::Bodies(first, end) => (first..end).contains(&contact.bodies[side]),
    };
    let [first, second] = objects;
    if has(0, first) && has(1, second) {
        Some(false)
    } else {
        (has(1, first) && has(0, second)).then_some(true)
    }
}

/// Writes what the contacts between two things do.
pub(super) fn contacts<T: Real>(
    model: &Model<T>,
    bodies: &[BodyMotion<T>],
    contacts: &[Contact<T>],
    objects: [SensorObject; 2],
    reading: ContactReading,
    values: &mut [T],
) {
    values.fill(T::ZERO);
    let all = contacts.iter().filter_map(|contact| {
        let is_reversed = matches(model, bodies, contact, objects)?;
        Some(Match { contact, is_reversed })
    });
    let found = T::from_f64(all.clone().map(|_| 1.0).sum());
    if found == T::ZERO {
        return;
    }
    let ContactReading { fields, count, reduction } = reading;
    let slots = values.chunks_exact_mut(fields.size());
    match reduction {
        ContactReduction::Total => {
            for slot in slots.take(1) {
                write(fields, found, &total(all.clone()), slot);
            }
        }
        ContactReduction::First => {
            for (one, slot) in all.zip(slots) {
                write(fields, found, &Told::new(&one, bodies), slot);
            }
        }
        ContactReduction::Nearest | ContactReduction::Strongest => {
            // The smallest comes first.
            let order = |one: &Match<'_, T>| match reduction {
                ContactReduction::Nearest => one.contact.distance,
                _ => -one.contact.force.iter().fold(T::ZERO, |sum, part| sum + *part * *part),
            };
            // Looks for the next one again and again. That needs no memory, and there are
            // only a few places.
            let mut last: Option<(T, usize)> = None;
            for slot in slots.take(usize::from(count)) {
                let mut next: Option<(T, usize, Match<'_, T>)> = None;
                for (number, one) in all.clone().enumerate() {
                    let order = order(&one);
                    let is_new = last
                        .is_none_or(|(value, at)| order > value || (order == value && number > at));
                    if is_new && next.as_ref().is_none_or(|(value, ..)| order < *value) {
                        next = Some((order, number, one));
                    }
                }
                let Some((value, number, one)) = next else { return };
                last = Some((value, number));
                write(fields, found, &Told::new(&one, bodies), slot);
            }
        }
    }
}

/// What a sensor can tell about a contact.
struct Told<T> {
    force: Vec3<T>,
    torque: Vec3<T>,
    distance: T,
    position: Vec3<T>,
    normal: Vec3<T>,
    tangent: Vec3<T>,
    velocity: Vec3<T>,
    rate: Vec3<T>,
}

impl<T: Real> Told<T> {
    fn new(one: &Match<'_, T>, bodies: &[BodyMotion<T>]) -> Self {
        let &Match { contact, is_reversed } = one;
        // Normal and tangent turn round, and so do the forces and velocities. In the axes
        // that they give, only the last part changes its sign.
        let sign = if is_reversed { -T::ONE } else { T::ONE };
        let seen = |[x, y, z]: [T; 3]| Vec3::new(x, y, z * sign);
        let [x, y, z, a, b, c] = contact.force;
        let [u, v, w, p, q, r] = relative_velocity(contact, bodies);
        Self {
            force: seen([x, y, z]),
            torque: seen([a, b, c]),
            distance: contact.distance,
            position: contact.position,
            normal: contact.frame.x * sign,
            tangent: contact.frame.y * sign,
            velocity: seen([u, v, w]),
            rate: seen([p, q, r]),
        }
    }
}

/// The sum of all forces, about the mean of their places weighted by the forces.
fn total<'a, T: Real>(all: impl Iterator<Item = Match<'a, T>> + Clone) -> Told<T> {
    let parts = all.map(|Match { contact, is_reversed }| {
        let sign = if is_reversed { -T::ONE } else { T::ONE };
        let [x, y, z, a, b, c] = contact.force.map(|part| part * sign);
        let [force, torque] = [Vec3::new(x, y, z), Vec3::new(a, b, c)];
        (contact.position, contact.frame.transpose_mul(force), contact.frame.transpose_mul(torque))
    });
    let (mut weight, mut middle) = (T::ZERO, Vec3::ZERO);
    for (position, force, _) in parts.clone() {
        let size = force.norm();
        weight += size;
        middle += position * size;
    }
    let least = T::from_f64(1e-15);
    let middle = middle * (T::ONE / weight.select_less(least, least, weight));
    let (mut sum, mut moment) = (Vec3::ZERO, Vec3::ZERO);
    for (position, force, torque) in parts {
        sum += force;
        moment += torque + (position - middle).cross(force);
    }
    let (one, zero) = (T::ONE, T::ZERO);
    Told {
        force: sum,
        torque: moment,
        distance: zero,
        position: middle,
        normal: Vec3::new(one, zero, zero),
        tangent: Vec3::new(zero, one, zero),
        velocity: Vec3::ZERO,
        rate: Vec3::ZERO,
    }
}

fn write<T: Real>(fields: ContactFields, found: T, told: &Told<T>, slot: &mut [T]) {
    let parts = [
        (fields.found, [found; 3], 1),
        (fields.force, told.force.to_array(), 3),
        (fields.torque, told.torque.to_array(), 3),
        (fields.distance, [told.distance; 3], 1),
        (fields.position, told.position.to_array(), 3),
        (fields.normal, told.normal.to_array(), 3),
        (fields.tangent, told.tangent.to_array(), 3),
        (fields.velocity, told.velocity.to_array(), 3),
        (fields.angular_velocity, told.rate.to_array(), 3),
    ];
    let mut at = 0;
    for (_, numbers, size) in parts.iter().filter(|(is_wanted, ..)| *is_wanted) {
        slot[at..at + size].copy_from_slice(&numbers[..*size]);
        at += size;
    }
}
