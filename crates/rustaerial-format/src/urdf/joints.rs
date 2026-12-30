//! Joints of URDF.

use super::{finite, numbers_text, only};
use crate::document::{Document, Element, NodeId};
use crate::pose;
use crate::report::Report;
use crate::value::Layers;
use rustaerial_math::Vec3;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Kind {
    Revolute,
    Continuous,
    Prismatic,
    Fixed,
    Floating,
    Planar,
    Spherical,
}

const KINDS: [(&str, Kind); 7] = [
    ("revolute", Kind::Revolute),
    ("continuous", Kind::Continuous),
    ("prismatic", Kind::Prismatic),
    ("fixed", Kind::Fixed),
    ("floating", Kind::Floating),
    ("planar", Kind::Planar),
    // Not in the description of URDF, but MuJoCo and Bullet read it.
    ("spherical", Kind::Spherical),
];

/// Vectors shorter than this have no direction. MuJoCo's `mjEPS`.
const SHORTEST: f64 = 1e-14;

/// The type of a joint. What is wrong is fixed.
pub(super) fn kind(joint: Element<'_>, report: &mut Report) -> Kind {
    let layers = Layers::only(joint);
    let has_all = layers.require(&["name", "type"], report);
    let kind = if has_all { layers.word("type", &KINDS, report) } else { None };
    kind.unwrap_or(Kind::Fixed)
}

/// Adds a joint to the body of its child, if it moves.
pub(super) fn add(
    joint: Element<'_>,
    kind: Kind,
    result: &mut Document,
    body: NodeId,
    report: &mut Report,
) {
    let axis = axis(joint, kind, report);
    // `planar` becomes two slides and a hinge, with the axis across the plane.
    let parts = match kind {
        Kind::Fixed => return,
        Kind::Revolute | Kind::Continuous => vec![("", "hinge", Some(axis))],
        Kind::Prismatic => vec![("", "slide", Some(axis))],
        Kind::Floating => vec![("", "free", None)],
        Kind::Spherical => vec![("", "ball", None)],
        Kind::Planar => {
            let attitude = pose::from_z(axis).unwrap_or(rustaerial_math::Quat::IDENTITY);
            vec![
                ("_TX", "slide", Some(attitude.rotate(Vec3::new(1.0, 0.0, 0.0)))),
                ("_TY", "slide", Some(attitude.rotate(Vec3::new(0.0, 1.0, 0.0)))),
                ("_RZ", "hinge", Some(axis)),
            ]
        }
    };
    let name = joint.value("name").unwrap_or_default();
    for (index, (suffix, kind_name, axis)) in parts.into_iter().enumerate() {
        let id = result.add_element(body, "joint", joint.place().clone());
        let name_place = joint.attribute("name").map_or(joint.place(), |found| &found.place);
        result.push_attribute(id, "name", format!("{name}{suffix}"), name_place.clone());
        result.push_attribute(id, "type", kind_name.into(), joint.place().clone());
        if let Some(axis) = axis {
            let place = only(joint, "axis").unwrap_or(joint).place().clone();
            result.push_attribute(id, "axis", numbers_text(&axis.to_array()), place);
        }
        add_dynamics(joint, result, id, report);
        // MuJoCo limits only the first of the three joints of a plane.
        if index == 0 {
            add_limits(joint, kind, result, id, report);
        }
    }
    if let Some(mimic) = only(joint, "mimic") {
        Layers::only(mimic).require(&["joint"], report);
        let text = "a joint that follows another is not supported yet, so this one moves freely; \
                    add-aerial-manipulation brings it";
        report.warn(mimic, text);
    }
}

fn axis(joint: Element<'_>, kind: Kind, report: &mut Report) -> Vec3<f64> {
    let default = Vec3::new(1.0, 0.0, 0.0);
    // Many files give an axis of zero to joints that do not need one.
    let needs_axis =
        matches!(kind, Kind::Revolute | Kind::Continuous | Kind::Prismatic | Kind::Planar);
    let Some(element) = only(joint, "axis").filter(|_| needs_axis) else { return default };
    let layers = Layers::only(element);
    layers.require(&["xyz"], report);
    let Some(axis) = finite(&layers, "xyz", report).map(Vec3::from_array) else { return default };
    if axis.norm() < SHORTEST {
        report.error_at(element, "xyz", "the axis must not be zero");
        return default;
    }
    axis
}

fn add_dynamics(joint: Element<'_>, result: &mut Document, id: NodeId, report: &mut Report) {
    let Some(dynamics) = only(joint, "dynamics") else { return };
    let layers = Layers::only(dynamics);
    for (name, new_name) in [("damping", "damping"), ("friction", "frictionloss")] {
        let Some(value) = layers.number(name, report) else { continue };
        let place = dynamics.attribute(name).map_or(dynamics.place(), |found| &found.place);
        result.push_attribute(id, new_name, numbers_text(&[value]), place.clone());
        if name == "friction" && value != 0.0 {
            let text = "the friction of a joint is not supported yet and has no effect; \
                        add-contact brings it";
            report.warn_at(dynamics, name, text);
        }
    }
}

fn add_limits(
    joint: Element<'_>,
    kind: Kind,
    result: &mut Document,
    id: NodeId,
    report: &mut Report,
) {
    let Some(limit) = only(joint, "limit") else { return };
    let layers = Layers::only(limit);
    let [lower, upper, effort, velocity] =
        ["lower", "upper", "effort", "velocity"].map(|name| layers.number(name, report));
    if velocity.is_some_and(|velocity| velocity != 0.0) {
        let text = "the limit of the velocity is not supported and has no effect";
        report.warn_at(limit, "velocity", text);
    }
    let mut set = |name, first: f64, second: f64, limited, given| {
        let place = limit.attribute(given).map_or(limit.place(), |found| &found.place);
        result.push_attribute(id, name, numbers_text(&[first, second]), place.clone());
        // Also if `autolimits` is off, which is about MuJoCo's own attributes.
        result.push_attribute(id, limited, "true".into(), place.clone());
    };
    if !matches!(kind, Kind::Continuous | Kind::Floating) {
        match (lower, upper) {
            (Some(lower), Some(upper)) if lower < upper => {
                set("range", lower, upper, "limited", "lower");
            }
            (None, None) => {}
            _ => {
                let text = "the limits have no effect, because 'lower' must be given and below \
                            'upper'";
                report.warn(limit, text);
            }
        }
    }
    let effort = effort.unwrap_or_default().abs();
    if effort > 0.0 && !matches!(kind, Kind::Floating | Kind::Spherical) {
        set("actuatorfrcrange", -effort, effort, "actuatorfrclimited", "effort");
    }
}
