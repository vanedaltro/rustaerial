//! Something that a person puts at a part, as a beginning: they know what it is, and the shape
//! of the part says where. Interfaces let them change the rest.

use rustaerial_math::Vec3;

use super::{bounds, rotors};
use crate::{
    Assembly, Feature, FeatureKind, Joint, JointKind, Rotor, Sensor, SensorKind, Settings,
};

/// A rotor at the axis of a part, such as a propeller or a motor. `None` for a part without a
/// shape.
#[must_use]
pub fn rotor_at(assembly: &Assembly, part: usize, settings: &Settings) -> Option<Rotor> {
    let axes = settings.axes.unwrap_or_default();
    let place = rotors::at(assembly, part, axes.up.vector())?;
    let [rotor] = rotors::suggestions(assembly, &[place], &axes).try_into().ok()?;
    let name = free("rotor", settings.rotors.iter().map(|own| &*own.name));
    Some(Rotor { name, confirmed: true, confidence: None, ..rotor })
}

/// A hinge that moves a part. Its axis is that of the largest hole or pin of the part, or goes
/// upwards through the middle. `None` for a part without a shape.
#[must_use]
pub fn joint_at(assembly: &Assembly, part: usize, settings: &Settings) -> Option<Joint> {
    let middle = middle(assembly, part)?;
    let own = &assembly.parts[part];
    let round = own.features.iter().filter(|feature| feature.kind != FeatureKind::Flat);
    let size = |feature: &Feature| feature.radius.unwrap_or(0.0);
    let round = round.max_by(|a, b| size(a).total_cmp(&size(b)));
    let (position, axis) = match round.map(|feature| own.frame * feature.frame) {
        Some(frame) => (frame.position, frame.axis_z()),
        None => (middle, settings.axes.unwrap_or_default().up.vector()),
    };
    Some(Joint {
        name: free("joint", settings.joints.iter().map(|own| &*own.name)),
        kind: JointKind::Hinge,
        parts: vec![own.path.clone()],
        position: position.to_array().map(|side| rotors::tidy(side, 1e-6)),
        axis: axis.to_array().map(|side| rotors::tidy(side, 1e-4)),
        range: None,
        confirmed: true,
        confidence: None,
        reason: format!("placed at '{}'", own.path),
    })
}

/// A sensor in the middle of a part. `None` for a part without a shape.
#[must_use]
pub fn sensor_at(assembly: &Assembly, part: usize, settings: &Settings) -> Option<Sensor> {
    let path = &assembly.parts.get(part)?.path;
    Some(Sensor {
        name: free("sensor", settings.sensors.iter().map(|own| &*own.name)),
        kind: SensorKind::Imu,
        part: Some(path.clone()),
        position: middle(assembly, part)?.to_array().map(|side| rotors::tidy(side, 1e-6)),
        axis: None,
        confirmed: true,
        confidence: None,
        reason: format!("placed at '{path}'"),
    })
}

fn middle(assembly: &Assembly, part: usize) -> Option<Vec3<f64>> {
    bounds(assembly, part).map(|[low, high]| (low + high) * 0.5)
}

/// The first name with a number that nothing has yet.
fn free<'n>(kind: &str, taken: impl Iterator<Item = &'n str>) -> String {
    let taken: Vec<&str> = taken.collect();
    let mut names = (1..).map(|number| format!("{kind}_{number}"));
    names.find(|name| !taken.contains(&&**name)).unwrap_or_default()
}
