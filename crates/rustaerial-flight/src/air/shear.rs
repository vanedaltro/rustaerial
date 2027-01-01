//! How wind that differs along a wing turns the air around it.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::StageInput;

/// Into how many parts a wing is divided. Each feels the wind at its middle, so a jet has to
/// be a quarter of the span wide to be noticed for sure.
const PARTS: u32 = 4;

/// The turning of the air that fits best to the wind along a wing, in rad/s and the axes of the
/// body. `middle` is that of the wing, in the body.
///
/// An aircraft with tables has one wind, and nothing in its tables says which part of the wing
/// carries how much. But they say what a turning does, and for a wing, air that rises on the left
/// is like air that rolls. So this gives a roll and a yaw. There is none about the left axis,
/// which would need the place of the tail.
///
/// Turbulence has a turning of its own, and a gust is the same everywhere. So neither is in this.
#[inline(never)]
pub(super) fn turning<T: Real>(
    input: &StageInput<'_, T>,
    body: usize,
    middle: Vec3<T>,
    span: T,
) -> Vec3<T> {
    let pose = &input.bodies[body].pose;
    let (mut roll, mut yaw, mut squares) = (T::ZERO, T::ZERO, T::ZERO);
    for part in 0..PARTS {
        let place = f64::from(2 * part + 1) / f64::from(2 * PARTS) - 0.5;
        let left = span * T::from_f64(place);
        let point = pose.point_to_parent(middle + Vec3::new(T::ZERO, left, T::ZERO));
        let wind = pose.rotation.transpose_mul(super::without_gusts(input, body, point));
        // Turning air has the velocity `turning x place`.
        roll += wind.z * left;
        yaw -= wind.x * left;
        squares += left * left;
    }
    if squares > T::ZERO { Vec3::new(roll / squares, T::ZERO, yaw / squares) } else { Vec3::ZERO }
}
