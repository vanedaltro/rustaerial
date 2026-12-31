//! What vehicles touch.

use rustaerial_dynamics::Contact;
use rustaerial_math::{Quat, Real, Vec3};
use rustaerial_model::State;

use crate::Setup;

/// What a vehicle touched during the last action. Every engine step looks at the contacts at
/// its start, so a touch that begins in the very last one is told after the next action.
///
/// Parts of one vehicle that touch each other do not count.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Touch<T> {
    /// Whether it touched the ground, or anything else that is no vehicle.
    pub world: bool,
    /// Whether it touched another vehicle. Both are told.
    pub vehicle: bool,
    /// Whether it touched something in the last engine step.
    pub is_now: bool,
    /// The largest speed at which it and something else met, in m/s, square to their
    /// surfaces and at the place where they touched. Nearly zero for a vehicle that stands.
    pub impact: T,
}

/// Adds the contacts of one engine step. `velocities` are those before the step, since those
/// after it have felt the contact already.
pub(crate) fn feel<T: Real>(
    setup: &Setup<T>,
    owners: &[Option<usize>],
    contacts: &[Contact<T>],
    state: &State<T>,
    velocities: &[T],
    touches: &mut [Touch<T>],
) {
    for touch in touches.iter_mut() {
        touch.is_now = false;
    }
    for contact in contacts {
        let agents = contact.bodies.map(|body| owners[body]);
        if agents[0] == agents[1] || !contact.is_touching(&setup.model) {
            continue;
        }
        let [first, second] = agents.map(|agent| {
            agent.map_or(Vec3::ZERO, |agent| {
                let vehicle = &setup.vehicles[agent];
                velocity_at(state, vehicle.positions, &velocities[vehicle.velocities..], contact)
            })
        });
        // The normal is from the first to the second.
        let speed = (first - second).dot(contact.normal());
        for (own, other) in [(agents[0], agents[1]), (agents[1], agents[0])] {
            let Some(own) = own else { continue };
            let touch = &mut touches[own];
            touch.is_now = true;
            touch.world |= other.is_none();
            touch.vehicle |= other.is_some();
            touch.impact = touch.impact.select_less(speed, speed, touch.impact);
        }
    }
}

/// The velocity of a vehicle, as if it were rigid, at the place of a contact.
fn velocity_at<T: Real>(
    state: &State<T>,
    positions: usize,
    velocities: &[T],
    contact: &Contact<T>,
) -> Vec3<T> {
    let place = &state.positions[positions..];
    let attitude = Quat::new(place[3], place[4], place[5], place[6]);
    let vector = |numbers: &[T]| Vec3::new(numbers[0], numbers[1], numbers[2]);
    let turn_rate = attitude.rotate(vector(&velocities[3..]));
    vector(velocities) + turn_rate.cross(contact.position - vector(place))
}
