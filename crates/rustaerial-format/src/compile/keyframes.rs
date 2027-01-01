//! `keyframe`: states that the model can start from.

use rustaerial_model::scene::Keyframe;
use rustaerial_model::{JointKind, JointSpec, Law};

use super::{Context, Scope};
use crate::document::Element;
use crate::memory::{self, reserve};
use crate::names::Kind;
use crate::report::Report;
use crate::value::Layers;

/// The numbers of all keyframes together. A small file can have many of them, and
/// each has a copy of the state of the whole model.
const MAX_NUMBERS: usize = 1 << 24;

/// Compiles the keyframes after everything whose state they hold.
pub(super) fn compile(context: &mut Context<'_, '_>) {
    let standard = standard(context);
    let size =
        [&standard.positions, &standard.velocities, &standard.controls, &standard.activations];
    let size = size.iter().map(|values| values.len()).sum::<usize>();
    for (number, source) in context.sources.iter().enumerate() {
        for element in source.section("keyframe") {
            if number != 0 {
                let text = "keyframes of attached models are not supported and have no effect";
                context.report.warn(element, text);
                continue;
            }
            if !context.count(element) {
                return;
            }
            let index = context.scene.keyframes.len();
            if (index + 1).saturating_mul(size) > MAX_NUMBERS {
                let text = format!("the keyframes have more than {MAX_NUMBERS} numbers");
                context.report.error(element, text);
                return;
            }
            if let Err(problem) = reserve(context.files, size, memory::NUMBER) {
                context.report.error(element, problem);
                return;
            }
            let scope = Scope::new(number);
            let name = context.names.add(Kind::Key, element, &scope, index, context.report);
            let key = read(context, element, &standard);
            context.scene.keyframes.push(Keyframe { name, ..key });
        }
    }
}

/// The values that keyframes start from: those of the model at rest.
fn standard(context: &Context<'_, '_>) -> Keyframe {
    let mut standard = Keyframe::default();
    for (_, body) in context.builder.bodies() {
        for joint in &body.joints {
            standard.velocities.extend(vec![0.0; joint.kind.velocities()]);
            match joint.kind {
                JointKind::Free => {
                    standard.positions.extend(body.position.to_array());
                    standard.positions.extend(body.attitude.normalized().to_array());
                }
                JointKind::Ball => standard.positions.extend([1.0, 0.0, 0.0, 0.0]),
                JointKind::Hinge | JointKind::Slide => standard.positions.push(joint.reference),
            }
        }
    }
    let actuators = context.builder.actuators();
    let activations = actuators.iter().map(|spec| {
        let of_dynamics = spec.law == Law::Affine && spec.dynamics.has_activation();
        spec.law.activation_count() + usize::from(of_dynamics)
    });
    let activations = activations.sum();
    let controls = actuators.iter().map(|spec| spec.law.control_count()).sum();
    standard.controls = vec![0.0; controls];
    standard.activations = vec![0.0; activations];
    standard
}

fn read(context: &mut Context<'_, '_>, element: Element<'_>, standard: &Keyframe) -> Keyframe {
    let layers = Layers::only(element);
    let has_other = context.has_other_actuators;
    let report = &mut *context.report;
    let mut key = Keyframe {
        name: String::new(),
        time: layers.number("time", report).unwrap_or(0.0),
        positions: list(&layers, "qpos", &standard.positions, false, report),
        velocities: list(&layers, "qvel", &standard.velocities, false, report),
        controls: list(&layers, "ctrl", &standard.controls, has_other, report),
        activations: list(&layers, "act", &standard.activations, has_other, report),
    };
    let joints = context.builder.bodies().flat_map(|(_, body)| &body.joints);
    normalize(joints, &mut key.positions);
    for (name, values) in [
        ("time", &[key.time][..]),
        ("qpos", &key.positions),
        ("qvel", &key.velocities),
        ("ctrl", &key.controls),
        ("act", &key.activations),
    ] {
        if !values.iter().all(|value| value.is_finite()) {
            report.error_at(element, name, format!("the numbers of '{name}' must be finite"));
        }
    }
    key
}

/// The numbers of an attribute. If there are fewer than `standard` has, the rest
/// comes from there, as in MuJoCo.
fn list(
    layers: &Layers<'_>,
    name: &str,
    standard: &[f64],
    may_differ: bool,
    report: &mut Report,
) -> Vec<f64> {
    let mut values = layers.list(name, report).unwrap_or_default();
    if values.len() > standard.len() {
        let (found, expected) = (values.len(), standard.len());
        if let Some(&element) = layers.elements().last() {
            if may_differ {
                let text = format!(
                    "'{name}' has {found} numbers and is ignored, because the actuators that are \
                     simulated have {expected}"
                );
                report.warn_at(element, name, text);
            } else {
                let text = format!("'{name}' must have at most {expected} numbers, not {found}");
                report.error_at(element, name, text);
            }
        }
        values.clear();
    }
    let given = values.len();
    values.extend(&standard[given..]);
    values
}

/// Gives all attitudes the length one. One without a length is no turn, as in
/// MuJoCo.
fn normalize<'j>(joints: impl Iterator<Item = &'j JointSpec>, positions: &mut [f64]) {
    let mut at = 0;
    for joint in joints {
        let size = joint.kind.positions();
        if let JointKind::Free | JointKind::Ball = joint.kind {
            let attitude = &mut positions[at + size - 4..at + size];
            let length = attitude.iter().map(|value| value * value).sum::<f64>().sqrt();
            if length < rustaerial_math::MINIMUM {
                attitude.copy_from_slice(&[1.0, 0.0, 0.0, 0.0]);
            } else {
                for value in attitude {
                    *value /= length;
                }
            }
        }
        at += size;
    }
}
