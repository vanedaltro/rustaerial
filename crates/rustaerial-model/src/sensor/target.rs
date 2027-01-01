//! What a sensor can be attached to.

use rustaerial_math::Real;

use super::{SensorObjectSpec, SensorSpec, SensorTargetKind, SensorTargetSpec, ZoneSpec};
use crate::contact::check_solid;
use crate::{BodyHandle, JointKind, JointSpec, ModelBuilder, Solid};

/// Checks that a sensor has a target of the right kind that is there.
pub(crate) fn check_target<T: Real>(
    builder: &ModelBuilder,
    spec: &SensorSpec,
) -> Result<(), String> {
    let info = spec.kind.info();
    let site = |site| builder.check_mount(site).map_err(String::from);
    let zone = |zone| check_zone::<T>(builder, zone);
    match (info.target, &spec.target) {
        (SensorTargetKind::Model, SensorTargetSpec::Model) => Ok(()),
        (SensorTargetKind::Site, SensorTargetSpec::Site { reference: Some(_), .. }) => {
            Err(format!("a sensor of this kind ({}) has no reference", info.name))
        }
        (
            SensorTargetKind::Site | SensorTargetKind::Frame,
            SensorTargetSpec::Site { site: place, reference },
        ) => [place].into_iter().chain(reference).try_for_each(site),
        (SensorTargetKind::Body, SensorTargetSpec::Body(body)) => check_body(builder, *body),
        (
            kind @ (SensorTargetKind::SingleJoint
            | SensorTargetKind::BallJoint
            | SensorTargetKind::LimitedJoint),
            SensorTargetSpec::Joint { body, joint },
        ) => {
            let body = body.0.checked_sub(1).and_then(|body| builder.bodies().nth(body));
            let joint = body.and_then(|(_, body)| body.joints.get(*joint));
            let joint = joint.ok_or("there is no such joint")?;
            check_joint(kind, joint)
                .map_err(|need| format!("a sensor of this kind ({}) needs {need}", info.name))
        }
        (SensorTargetKind::Actuator, SensorTargetSpec::Actuator(actuator)) => {
            known(*actuator < builder.actuators().len(), "actuator")
        }
        (
            kind @ (SensorTargetKind::Tendon | SensorTargetKind::LimitedTendon),
            SensorTargetSpec::Tendon(tendon),
        ) => {
            let tendon = builder.tendons().get(*tendon).ok_or("there is no such tendon")?;
            if kind == SensorTargetKind::LimitedTendon && tendon.limit.is_none() {
                let kind = info.name;
                return Err(format!("a sensor of this kind ({kind}) needs a tendon with limits"));
            }
            Ok(())
        }
        (SensorTargetKind::Rotor, SensorTargetSpec::Rotor(rotor)) => {
            known(*rotor < builder.rotors().len(), "rotor")
        }
        (SensorTargetKind::Battery, SensorTargetSpec::Battery(battery)) => {
            known(*battery < builder.batteries().len(), "battery")
        }
        (SensorTargetKind::Zone, SensorTargetSpec::Zone(spec)) => zone(spec),
        (
            SensorTargetKind::SiteInZone,
            SensorTargetSpec::SiteInZone { site: place, zone: spec },
        ) => site(place).and_then(|()| zone(spec)),
        (SensorTargetKind::Contact, SensorTargetSpec::Contact { first, second }) => {
            check_object::<T>(builder, first)?;
            if matches!(second, SensorObjectSpec::Zone(_)) {
                return Err("only the first of the two things can be a zone".into());
            }
            check_object::<T>(builder, second)
        }
        (SensorTargetKind::Between, SensorTargetSpec::Between { first, second, reach }) => {
            check_between::<T>(builder, [first, second], *reach)
        }
        (target, _) => {
            Err(format!("a sensor of this kind ({}) belongs to {}", info.name, target.name()))
        }
    }
}

fn known(is_known: bool, what: &str) -> Result<(), String> {
    if is_known { Ok(()) } else { Err(format!("there is no such {what}")) }
}

fn check_body(builder: &ModelBuilder, body: BodyHandle) -> Result<(), String> {
    known(body.0 <= builder.bodies().len(), "body")
}

/// Says what the joint would have to be, if it is not.
fn check_joint(kind: SensorTargetKind, joint: &JointSpec) -> Result<(), &'static str> {
    match kind {
        SensorTargetKind::BallJoint if joint.kind != JointKind::Ball => Err("a ball joint"),
        SensorTargetKind::SingleJoint if joint.kind.velocities() != 1 => {
            Err("a hinge or slide joint")
        }
        SensorTargetKind::LimitedJoint if joint.limit.is_none() => Err("a joint with limits"),
        _ => Ok(()),
    }
}

fn check_zone<T: Real>(builder: &ModelBuilder, zone: &ZoneSpec) -> Result<(), String> {
    builder.check_mount(&zone.place)?;
    if matches!(zone.solid, Solid::HeightField(_)) {
        return Err("a zone cannot be a height field".into());
    }
    Ok(check_solid::<T>(zone.solid, builder.mesh_count(), 0)?)
}

fn check_object<T: Real>(builder: &ModelBuilder, object: &SensorObjectSpec) -> Result<(), String> {
    match object {
        SensorObjectSpec::Anything => Ok(()),
        SensorObjectSpec::Shape(shape) => known(*shape < builder.shapes().len(), "shape"),
        SensorObjectSpec::Body(body) | SensorObjectSpec::Subtree(body) => {
            check_body(builder, *body)
        }
        SensorObjectSpec::Zone(zone) => check_zone::<T>(builder, zone),
    }
}

/// A distance needs two things that are not the same, and no terrain.
fn check_between<T: Real>(
    builder: &ModelBuilder,
    objects: [&SensorObjectSpec; 2],
    reach: f64,
) -> Result<(), String> {
    if !(0.0..=1e12).contains(&reach) {
        return Err("its reach must be from 0 to 1e12".into());
    }
    for object in objects {
        check_object::<T>(builder, object)?;
        let has_field = builder.shapes().iter().enumerate().any(|(number, shape)| {
            let is_meant = match object {
                SensorObjectSpec::Shape(other) => number == *other,
                SensorObjectSpec::Body(body) => shape.body == *body,
                SensorObjectSpec::Subtree(body) => builder.is_below(shape.body, *body),
                SensorObjectSpec::Anything | SensorObjectSpec::Zone(_) => false,
            };
            is_meant && matches!(shape.solid, Solid::HeightField(_))
        });
        if has_field {
            return Err("a height field has no distance".into());
        }
        if *object == SensorObjectSpec::Anything {
            return Err("a distance needs two things, and not just anything".into());
        }
    }
    if objects[0] == objects[1] {
        return Err("a thing has no distance to itself".into());
    }
    Ok(())
}
