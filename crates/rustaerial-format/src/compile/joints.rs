//! `joint` and `freejoint`. The checks are those of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use rustaerial_math::Vec3;
use rustaerial_model::scene::JointLimits;
use rustaerial_model::{JointKind, JointSpec, Limit, Range};

use super::actuators::{LIMITED, Limits};
use super::bodies::Item;
use super::contact;
use super::mass::LEAST;
use super::{Context, Source};
use crate::names::Kind;
use crate::report::Report;
use crate::settings::Settings;
use crate::value::Layers;

const KINDS: [(&str, JointKind); 4] = [
    ("free", JointKind::Free),
    ("ball", JointKind::Ball),
    ("slide", JointKind::Slide),
    ("hinge", JointKind::Hinge),
];

pub(super) fn check_default(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) {
    read(layers, source, report);
    contact::softness(layers, ["solreflimit", "solimplimit"], report);
    layers.number("margin", report);
    spring_damper(layers, report);
}

/// The joint of an element, with its place in the body.
pub(super) fn compile<'a>(context: &mut Context<'a, '_>, item: &Item<'a>) -> JointSpec {
    let Item { element, scope } = item;
    let index = context.scene.joint_limits.len();
    let name = context.names.add(Kind::Joint, *element, scope, index, context.report);
    if element.name() == "freejoint" {
        context.scene.joint_limits.push(None);
        return JointSpec { name, kind: JointKind::Free, ..JointSpec::default() };
    }
    let layers = context.layers(*element, scope);
    let source = &context.sources[scope.source];
    let joint = read(&layers, source, context.report);
    let spring_damper = spring_damper(&layers, context.report);
    context.tuning.joints.extend(spring_damper.map(|values| (index, values)));
    let source = &context.sources[scope.source];
    let limit = limit(&layers, joint.kind, &source.settings, context.report);
    let shown = |Range { lower, upper }: Range<f64>| JointLimits { lower, upper };
    context.scene.joint_limits.push(limit.map(|limit| shown(limit.range)));
    let axis = scope.frame.attitude.rotate(joint.axis);
    let has_axis = matches!(joint.kind, JointKind::Hinge | JointKind::Slide);
    // The builder reports one that is zero.
    if has_axis && axis != Vec3::ZERO && axis.dot(axis) < LEAST {
        let text = "attribute 'axis' is too short, it needs a length above 1e-7";
        context.report.error_at(*element, "axis", text);
    }
    JointSpec { name, axis, anchor: scope.frame.point(joint.anchor), limit, ..joint }
}

/// Everything but the name and the limits.
fn read(layers: &Layers<'_>, source: &Source<'_>, report: &mut Report) -> JointSpec {
    let settings = &source.settings;
    let kind = layers.word("type", &KINDS, report).unwrap_or(JointKind::Hinge);
    let vector = |values: Option<[f64; 3]>| values.map(Vec3::from_array);
    let mut number = |name| layers.number(name, report).unwrap_or(0.0);
    let (spring_reference, reference) = (number("springref"), number("ref"));
    let armature = number("armature");
    let angle = |value| if kind == JointKind::Hinge { settings.angle(value) } else { value };
    JointSpec {
        name: String::new(),
        kind,
        axis: vector(layers.numbers("axis", report)).unwrap_or(JointSpec::default().axis),
        anchor: vector(layers.numbers("pos", report)).unwrap_or(Vec3::ZERO),
        damping: first_of_polynomial(layers, "damping", report),
        stiffness: first_of_polynomial(layers, "stiffness", report),
        spring_reference: angle(spring_reference),
        reference: angle(reference),
        armature,
        actuator_force_range: actuator_forces(layers, kind, source, report),
        limit: None,
        friction_loss: contact::friction_loss(layers, report),
    }
}

/// `springdamper`: the time constant and the damping ratio that the joint should
/// have, if it gives them.
fn spring_damper(layers: &Layers<'_>, report: &mut Report) -> Option<[f64; 2]> {
    let values: [f64; 2] = layers.numbers("springdamper", report)?;
    if values == [0.0; 2] {
        return None;
    }
    if !values.iter().all(|&value| value > 0.0) {
        let element = *layers.elements().last()?;
        let text = "both numbers of 'springdamper' must be above zero";
        report.error_at(element, "springdamper", text);
        return None;
    }
    Some(values)
}

/// The limits of the sum of all actuator forces.
fn actuator_forces(
    layers: &Layers<'_>,
    kind: JointKind,
    source: &Source<'_>,
    report: &mut Report,
) -> Option<Range<f64>> {
    let mut limits = Limits::default();
    limits.read(layers, "actuatorfrc", report);
    let element = *layers.elements().last()?;
    if !matches!(kind, JointKind::Hinge | JointKind::Slide) {
        return None;
    }
    limits.resolve(element, "actuatorfrc", source, report)
}

/// `damping` and `stiffness` can have two more numbers, for forces that grow with
/// the square and the cube. These are not supported.
pub(super) fn first_of_polynomial(layers: &Layers<'_>, name: &str, report: &mut Report) -> f64 {
    let [linear, square, cube] = layers.some_numbers(name, [0.0; 3], report);
    if (square, cube) != (0.0, 0.0) {
        let given = layers.elements().iter().rev().copied().find(|e| e.attribute(name).is_some());
        if let Some(element) = given {
            let text = format!("only the first number of '{name}' is supported and has an effect");
            report.warn_at(element, name, text);
        }
    }
    linear
}

/// The limit of a joint that has one.
fn limit(
    layers: &Layers<'_>,
    kind: JointKind,
    settings: &Settings,
    report: &mut Report,
) -> Option<Limit<f64>> {
    let softness = contact::softness(layers, ["solreflimit", "solimplimit"], report);
    let margin = layers.number("margin", report).unwrap_or(0.0);
    let range: Option<[f64; 2]> = layers.numbers("range", report);
    let limited = layers.word("limited", &LIMITED, report).flatten();
    let element = *layers.elements().last()?;
    if kind == JointKind::Free {
        return None;
    }
    let [lower, upper] = range.unwrap_or_default();
    let has_range = (lower, upper) != (0.0, 0.0);
    if limited.is_none() && has_range && !settings.automatic_limits {
        let text = "a joint with 'range' also needs 'limited', because 'autolimits' is false";
        report.error_at(element, "range", text);
    }
    if !limited.unwrap_or(lower < upper) {
        return None;
    }
    let problem = match kind {
        JointKind::Ball if lower != 0.0 => "the range of a ball joint must begin with 0",
        JointKind::Ball => "",
        _ if lower >= upper => "the first number of the range must be the smaller one",
        _ => "",
    };
    if !problem.is_empty() {
        report.error_at(element, "range", problem);
        return None;
    }
    let angle = |value| if kind == JointKind::Slide { value } else { settings.angle(value) };
    let range = Range { lower: angle(lower), upper: angle(upper) };
    Some(Limit { range, margin, softness })
}
