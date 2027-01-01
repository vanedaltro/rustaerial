//! The magnetic field that control systems measure.

use rustaerial_math::{Mat3, Real, Vec3};
use rustaerial_model::Model;
use rustaerial_model::aircraft::Source;

use super::look::Look;
use crate::surroundings::MagneticField;

/// The field in world axes: that of the Earth if the place of the model has a year, and otherwise
/// that of the options, as for [`Surroundings`](crate::Surroundings).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Magnetic<T>(MagneticField<T>);

impl<T: Real> Magnetic<T> {
    /// `None` if nothing measures it.
    pub fn new(model: &Model<T>) -> Option<Self> {
        let mut seen = model.aircraft().iter().flat_map(|aircraft| &aircraft.control.seen);
        seen.find(|seen| matches!(seen.view.source, Source::Magnetic(_)))?;
        let options = model.options();
        let of_earth =
            options.place.and_then(|place| Some(MagneticField::new(&place, place.year?)));
        Some(Self(match of_earth {
            Some(MagneticField { at_origin, slope }) => MagneticField {
                at_origin: at_origin.cast(),
                slope: Mat3::from_rows(slope.x.cast(), slope.y.cast(), slope.z.cast()),
            },
            None => MagneticField { at_origin: options.magnetic_field, slope: Mat3::ZERO },
        }))
    }

    /// Its part along an axis of the body: x forward, y left or z up, by its number.
    pub fn along(&self, look: &Look<'_, T>, axis: u8) -> T {
        let pose = &look.input.bodies[look.aircraft.body].pose;
        let here = self.0.at_origin + self.0.slope * pose.position;
        let Vec3 { x, y, z } = look.rotation.transpose_mul(here);
        match axis {
            0 => x,
            1 => y,
            _ => z,
        }
    }
}
