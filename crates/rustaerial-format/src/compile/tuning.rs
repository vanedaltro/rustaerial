//! Springs and dampers that a file gives relative to the inertia that they
//! move: `springdamper` of joints, and `dampratio` of actuators.
//!
//! Adapted from `mjCModel::AutoSpringDamper` and `setDampRatio` of MuJoCo 4.2.0,
//! see THIRD-PARTY.md.

use rustaerial_dynamics::Mobility;
use rustaerial_math::MINIMUM;
use rustaerial_model::State;

use super::Context;

/// What has to wait until the whole model is known.
#[derive(Default)]
pub(crate) struct Tuning {
    /// Joints by number, with time constant and damping ratio.
    pub joints: Vec<(usize, [f64; 2])>,
    /// Actuators by number, with the damping ratio.
    pub actuators: Vec<(usize, f64)>,
}

pub(super) fn compile(context: &mut Context<'_, '_>) {
    let Tuning { joints, actuators } = &context.tuning;
    if joints.is_empty() && actuators.is_empty() {
        return;
    }
    // Without a model the mistakes are reported later.
    let Ok(model) = context.builder.build::<f64>() else { return };
    let state = State::new(&model);
    let Ok(mobility) = Mobility::new(&model, &state) else { return };

    let handles: Vec<_> = context.builder.bodies().map(|(handle, _)| handle).collect();
    for &(joint, [time, ratio]) in joints {
        let (Some(moved), Some(ease)) = (model.joints().get(joint), mobility.joint(joint)) else {
            continue;
        };
        let inertia = 1.0 / ease.max(MINIMUM);
        // The bodies of the builder are in the order of the model.
        let first = model.bodies()[moved.body].joints.start;
        let body = context.builder.body_mut(handles[moved.body - 1]);
        if let Some(spec) = body.and_then(|body| body.joints.get_mut(joint - first)) {
            spec.stiffness = inertia / (time * time * ratio * ratio).max(MINIMUM);
            spec.damping = 2.0 * inertia / time.max(MINIMUM);
        }
    }
    for &(actuator, ratio) in actuators {
        let ease = mobility.actuator(actuator).unwrap_or(0.0);
        let mass = if ease > MINIMUM { 1.0 / ease } else { 0.0 };
        if let Some(spec) = context.builder.actuators_mut().get_mut(actuator) {
            spec.bias[2] = -ratio * 2.0 * (-spec.bias[1] * mass).sqrt();
        }
    }
}
