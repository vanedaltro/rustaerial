//! Finds how a vehicle lies in the axes of its file.

use rustaerial_math::Vec3;

use super::rotors::Place;
use super::words::Meaning;
use super::{Thing, bounds};
use crate::surface::around;
use crate::{Assembly, AxesSettings, Direction};

type Vector = Vec3<f64>;

/// The middle of all rotors.
pub(super) fn middle(places: &[Place]) -> Option<Vector> {
    #[allow(clippy::cast_precision_loss, reason = "there are few rotors")]
    let count = places.len() as f64;
    let sum = places.iter().fold(Vector::ZERO, |sum, own| sum + own.center);
    (!places.is_empty()).then(|| sum * (1.0 / count))
}

/// The axes that fit the rotors and the camera better than the usual ones, with a reason.
/// `None` if those fit.
pub(super) fn suggest(
    assembly: &Assembly,
    things: &[Thing],
    places: &[Place],
) -> Option<(AxesSettings, String)> {
    // Two rotors have no plane.
    let middle = middle(places).filter(|_| places.len() > 2)?;
    let whole = (0..assembly.parts.len()).filter(|own| assembly.parts[*own].parent.is_none());
    let [low, high] = whole.filter_map(|own| bounds(assembly, own)).reduce(around)?;
    let size = (high - low).norm();
    let old = AxesSettings::default();
    let mut own = old;
    let mut reasons = Vec::new();

    // Up is along the rotors, if all are parallel and not only turned a little.
    let axis = places[0].axis;
    let is_parallel = places.iter().all(|place| place.axis.dot(axis).abs() > 0.99);
    if is_parallel && axis.dot(old.up.vector()).abs() < 0.5 {
        // What carries the rotors is under them.
        let body = (low + high) * 0.5;
        let up = if axis.dot(middle - body) < 0.0 { -axis } else { axis };
        if let Some(up) = nearest(up) {
            own.up = up;
            reasons.push("the rotors turn about this axis, and more is under them than above");
        }
    }

    // The camera looks to the front.
    let up = own.up.vector();
    let camera = things.iter().find(|thing| thing.meaning == Some(Meaning::Camera));
    let camera = camera.and_then(|thing| bounds(assembly, thing.owner));
    let ahead = camera.map(|[low, high]| (low + high) * 0.5 - middle);
    let ahead = ahead.map(|way| way - up * way.dot(up)).filter(|way| way.norm() > 0.1 * size);
    let front = ahead.and_then(|way| nearest(way * (1.0 / way.norm())));
    if let Some(front) = front.filter(|front| *front != old.front) {
        own.front = front;
        reasons.push("the camera is in front");
    }
    if own.up.vector().cross(own.front.vector()) == Vector::ZERO {
        // Without a camera, any level direction does, as long as somebody looks at it.
        own.front = Direction::ALL.into_iter().find(|own| own.vector().dot(up) == 0.0)?;
        reasons.push("nothing shows where the front is");
    }

    // Some files are drawn far away from their origin.
    if (middle - Vector::from_array(old.origin)).norm() > 0.5 * size {
        own.origin = middle.to_array().map(|side| super::rotors::tidy(side, 1e-4));
        reasons.push("the origin of the file is far away, so the middle of the rotors is better");
    }
    (own != old).then(|| (own, reasons.join("; ")))
}

/// The axis of the file that is nearest to a direction, if it is within 30 degrees.
fn nearest(way: Vector) -> Option<Direction> {
    Direction::ALL.into_iter().find(|own| own.vector().dot(way) > 0.866)
}
