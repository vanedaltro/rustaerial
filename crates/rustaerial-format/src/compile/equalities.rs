//! `equality`. The checks are those of `OneEquality` and `mjCEquality` in MuJoCo 4.2.0, and
//! places are found as in `setFixed` of `engine_setconst.c`, see THIRD-PARTY.md.

use rustaerial_math::{Quat, Vec3};
use rustaerial_model::{
    BodyHandle, DescribedPoses, EqualityKindSpec, EqualitySpec, JointKind, JointPlace, MountSpec,
};

use super::copies::{self, Copy, Reference};
use super::{Context, Origin, contact};
use crate::document::Element;
use crate::names::Kind;
use crate::report::Report;
use crate::value::Layers;

/// All kinds share their defaults, which have these attributes.
pub(super) fn check_default(layers: &Layers<'_>, report: &mut Report) {
    layers.boolean("active", report);
    contact::softness(layers, ["solref", "solimp"], report);
}

/// What the elements refer to, by number.
struct Things {
    handles: Vec<BodyHandle>,
    joints: Vec<super::JointPlace>,
    poses: DescribedPoses,
}

/// Compiles the equalities. Bodies, sites, joints and tendons must be there.
pub(super) fn compile(context: &mut Context<'_, '_>) {
    let mut all = Vec::new();
    let sources = context.sources;
    'files: for (number, source) in sources.iter().enumerate() {
        for element in source.section("equality") {
            let Some(references) = references(element, context.report) else { continue };
            if !copies::add(context, number, element, &references, &mut all) {
                break 'files;
            }
        }
    }
    if all.is_empty() {
        return;
    }
    copies::sort(&mut all);
    let things = Things {
        handles: context.body_handles(),
        joints: context.joints(),
        poses: context.builder.described_poses(),
    };
    for copy in &all {
        add(context, copy, &things);
    }
}

/// What an equality names. `None` for one that is not read, or that does not say what it
/// holds.
fn references<'a>(element: Element<'a>, report: &mut Report) -> Option<Vec<Reference<'a>>> {
    let (kind, [first, second]) = match element.name() {
        "connect" | "weld" => {
            let is_weld = element.name() == "weld";
            let gives = |name: &&str| element.attribute(name).is_some();
            let of_sites = ["site1", "site2"].iter().filter(|name| gives(name)).count();
            let given = ["body1", "body2", "anchor", "relpose"].into_iter().find(gives);
            let needed: &[&str] = if is_weld { &["body1"] } else { &["body1", "anchor"] };
            if let (Some(given), true) = (given, of_sites > 0) {
                let text = format!("'site1' and 'site2' cannot be together with '{given}'");
                report.error_at(element, given, text);
                return None;
            }
            if of_sites != 2 && !needed.iter().all(gives) {
                let bodies = if is_weld { "'body1'" } else { "'body1' and 'anchor'" };
                report.error(element, format!("it needs {bodies}, or 'site1' and 'site2'"));
                return None;
            }
            let bodies = (Kind::Body, ["body1", "body2"]);
            if of_sites == 2 { (Kind::Site, ["site1", "site2"]) } else { bodies }
        }
        "joint" => (Kind::Joint, ["joint1", "joint2"]),
        "tendon" => (Kind::Tendon, ["tendon1", "tendon2"]),
        // Soft bodies are not read.
        _ => return None,
    };
    if !Layers::only(element).require(&[first], report) {
        return None;
    }
    let mut all = vec![Reference { kind, element, attribute: first }];
    // Without a second one, it is the world, or nothing.
    if element.value(second).is_some_and(|name| !name.is_empty()) {
        all.push(Reference { kind, element, attribute: second });
    }
    Some(all)
}

fn add<'a>(context: &mut Context<'a, '_>, copy: &Copy<'a>, things: &Things) {
    let Copy { element, scope, targets } = copy;
    let errors = context.report.errors();
    let number = context.builder.equalities().len();
    let name = context.names.add(Kind::Equality, *element, scope, number, context.report);
    let layers = context.layers(*element, scope);
    let softness = contact::softness(&layers, ["solref", "solimp"], context.report);
    let is_active = layers.boolean("active", context.report).unwrap_or(true);
    let is_twice = match targets[..] {
        [first, second] => first == second,
        // The world is the second body then.
        [first] => first == 0 && matches!(element.name(), "connect" | "weld"),
        _ => false,
    };
    if is_twice {
        context.report.error(*element, "it needs two different things to hold together");
        return;
    }
    let kind = match element.name() {
        "connect" | "weld" => places(context, copy, things),
        "joint" => {
            let place = |joint: usize| {
                let (body, joint, kind) = *things.joints.get(joint)?;
                matches!(kind, JointKind::Hinge | JointKind::Slide)
                    .then_some(JointPlace { body, joint })
            };
            let polynomial = polynomial(&layers, context.report);
            let leader = targets.get(1).map(|joint| place(*joint));
            let follower = place(targets[0]);
            if follower.is_none() || leader == Some(None) {
                context.report.error(*element, "only hinge and slide joints can be equal");
            }
            follower.map(|follower| EqualityKindSpec::Joints {
                follower,
                leader: leader.flatten(),
                polynomial,
            })
        }
        _ => Some(EqualityKindSpec::Tendons {
            follower: targets[0],
            leader: targets.get(1).copied(),
            polynomial: polynomial(&layers, context.report),
        }),
    };
    let Some(kind) = kind else { return };
    context.origins.equalities.push(Origin::new(*element, errors, context.report));
    context.builder.add_equality(EqualitySpec { name, kind, softness, is_active });
}

fn polynomial(layers: &Layers<'_>, report: &mut Report) -> [f64; 5] {
    layers.some_numbers("polycoef", [0.0, 1.0, 0.0, 0.0, 0.0], report)
}

/// The two places that a `connect` or `weld` holds together.
fn places(
    context: &mut Context<'_, '_>,
    Copy { element, targets, .. }: &Copy<'_>,
    Things { handles, poses, .. }: &Things,
) -> Option<EqualityKindSpec> {
    // These have no defaults.
    let layers = Layers::only(*element);
    let is_weld = element.name() == "weld";
    let is_of_sites = element.attribute("site1").is_some();
    let position = layers.numbers("anchor", context.report).map_or(Vec3::ZERO, Vec3::from_array);
    let pose: Option<[f64; 7]> = layers.numbers("relpose", context.report);
    let torque_scale = layers.number("torquescale", context.report).unwrap_or(1.0);
    let places = if is_of_sites {
        [context.mount(targets[0], handles)?, context.mount(targets[1], handles)?]
    } else {
        let body = |at: usize| handles.get(targets.get(at).copied().unwrap_or(0)).copied();
        let (first, second) = (body(0)?, body(1)?);
        let at = |body, position| MountSpec { body, position, attitude: Quat::IDENTITY };
        if is_weld {
            let anchor = at(second, position);
            // Without an attitude, the bodies keep the pose that they have in the file.
            let given = pose.map(|[x, y, z, attitude @ ..]| (Vec3::new(x, y, z), attitude));
            let own = match given.filter(|(_, attitude)| *attitude != [0.0; 4]) {
                Some((position, attitude)) => {
                    let attitude = Quat::from_array(attitude);
                    let is_turn = attitude.norm() >= rustaerial_math::MINIMUM;
                    let attitude = if is_turn { attitude } else { Quat::IDENTITY };
                    MountSpec { body: first, position, attitude }
                }
                None => poses.seen_from(first, &anchor)?,
            };
            [own, anchor]
        } else {
            let anchor = at(first, position);
            [anchor, poses.seen_from(second, &anchor)?]
        }
    };
    Some(if is_weld {
        EqualityKindSpec::Weld { places, torque_scale }
    } else {
        EqualityKindSpec::Connect(places)
    })
}
