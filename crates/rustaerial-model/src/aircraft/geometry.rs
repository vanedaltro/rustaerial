//! The size of an aircraft.

use rustaerial_math::{Real, Vec3};

/// The sizes that aerodynamic data refers to.
///
/// Points are in the axes of the drawing: x aft, y to the right and z up, from any origin.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Geometry<T> {
    /// The area of the wing. Each copy can change it.
    pub wing_area: T,
    /// The span of the wing.
    pub span: T,
    /// The mean chord of the wing.
    pub chord: T,
    /// The angle between the wing and the forward axis.
    pub incidence: T,
    /// The area of the horizontal tail.
    pub tail_area: T,
    /// How far it is behind the centre of mass.
    pub tail_arm: T,
    /// The area of the vertical tail.
    pub fin_area: T,
    /// How far it is behind the centre of mass.
    pub fin_arm: T,
    /// Where the forces of the air act. Each copy can change it.
    pub reference_point: Vec3<T>,
    /// Where the eyes of the pilot are.
    pub eye_point: Vec3<T>,
    /// The point that programs draw at the position of the aircraft.
    pub visual_point: Vec3<T>,
    /// The origin of the body.
    pub body_origin: Vec3<T>,
}

impl<T: Real> Geometry<T> {
    /// A point of the drawing in the axes of the body.
    #[inline]
    #[must_use]
    pub fn to_body(&self, point: Vec3<T>) -> Vec3<T> {
        let Vec3 { x, y, z } = point - self.body_origin;
        Vec3::new(-x, -y, z)
    }

    /// A point of the body in the axes of the drawing.
    #[inline]
    #[must_use]
    pub fn to_drawing(&self, point: Vec3<T>) -> Vec3<T> {
        Vec3::new(-point.x, -point.y, point.z) + self.body_origin
    }

    /// The same in another number type.
    #[must_use]
    pub fn cast<U: Real>(&self) -> Geometry<U> {
        let one = |value: T| U::from_f64(value.to_f64());
        Geometry {
            wing_area: one(self.wing_area),
            span: one(self.span),
            chord: one(self.chord),
            incidence: one(self.incidence),
            tail_area: one(self.tail_area),
            tail_arm: one(self.tail_arm),
            fin_area: one(self.fin_area),
            fin_arm: one(self.fin_arm),
            reference_point: self.reference_point.cast(),
            eye_point: self.eye_point.cast(),
            visual_point: self.visual_point.cast(),
            body_origin: self.body_origin.cast(),
        }
    }

    /// Whether all numbers are finite.
    pub(crate) fn is_finite(&self) -> bool {
        let sizes = [
            self.wing_area,
            self.span,
            self.chord,
            self.incidence,
            self.tail_area,
            self.tail_arm,
            self.fin_area,
            self.fin_arm,
        ];
        let points = [self.reference_point, self.eye_point, self.visual_point, self.body_origin];
        sizes.into_iter().all(Real::is_finite) && points.into_iter().all(Vec3::is_finite)
    }
}
