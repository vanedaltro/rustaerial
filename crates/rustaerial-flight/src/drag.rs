use rustaerial_math::{Mat3, Real, SpatialMatrix};
use rustaerial_model::{ForceStage, Forces, Model, StageInput};

use crate::air::Flow;

/// Drag by areas along the axes of a body, for
/// [`StageKind::Aerodynamics`](rustaerial_model::StageKind::Aerodynamics).
///
/// With the velocity `v` of the centre of mass through the air, the force there is
///
/// ```text
/// -density / 2 * |v| * (areas times v, axis by axis)
/// ```
///
/// where the areas include the drag coefficient. So a body with three equal areas has
/// the same drag in every attitude. There is no torque. The density is the
/// [`air_density`](rustaerial_model::Options::air_density) of the model, or that at its altitude
/// if the model has an [atmosphere](rustaerial_model::air::AtmosphereSpec).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AreaDrag;

impl AreaDrag {
    /// `None` if the model has no drag areas.
    #[must_use]
    pub fn new<T: Real>(model: &Model<T>) -> Option<Self> {
        (!model.drags().is_empty()).then_some(Self)
    }
}

impl<T: Real> ForceStage<T> for AreaDrag {
    fn apply(&self, input: &StageInput<'_, T>, forces: &mut Forces<T>) {
        let options = input.model.options();
        let variation = &input.state.variation;
        let flow = Flow::new(input);
        let wants_damping = forces.wants_damping();
        for (drag, factor) in input.model.drags().iter().zip(&variation.drags) {
            let center = input.state.masses[drag.body].center;
            let (wind, share) = flow.around(drag.body, center);
            let velocity = input.bodies[drag.body].air_velocity(center, wind);
            let density = options.air_density * share;
            let half_density = density * T::HALF;
            let speed = velocity.norm();
            let scale = drag.area * (half_density * *factor);
            let load = &mut forces.bodies_mut()[drag.body];
            load.add_force(-scale.component_mul(velocity) * speed, center);
            if wants_damping && speed > T::ZERO {
                let slope = Mat3::diagonal(scale * speed)
                    + Mat3::outer(scale.component_mul(velocity), velocity) * (T::ONE / speed);
                // The velocity of the centre is `v - center x w` for the motion of the
                // origin, and its force has the torque `center x f`.
                let arm = Mat3::skew(center);
                load.damping += SpatialMatrix {
                    angular_to_torque: -(arm * slope * arm),
                    linear_to_torque: arm * slope,
                    angular_to_force: -(slope * arm),
                    linear_to_force: slope,
                };
            }
        }
    }
}
