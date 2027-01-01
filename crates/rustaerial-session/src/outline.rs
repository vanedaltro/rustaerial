//! The parts of a model as a tree, for people to look through.

use rustaerial::Model;
use rustaerial::model::{SensorTarget, Target};
use serde::Serialize;

use crate::Session;
use crate::names::segment;

/// What kind of part it is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum PartKind {
    /// A body. The world is the first part.
    Body,
    /// A joint, on the body that it moves.
    Joint,
    /// An actuator, on the body on which it, or its rotor, acts.
    Actuator,
    /// A rotor, on the body that carries it.
    Rotor,
    /// A sensor, on the body that carries it.
    Sensor,
    /// A battery, which is on no certain body, so it is below the world.
    Battery,
}

/// A part of a model.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Part {
    /// What it is.
    pub kind: PartKind,
    /// Its name for people. Its number, as `@0`, if it has none.
    pub name: String,
    /// The beginning of the paths of its values, such as `rotor/front_left`.
    pub path: String,
    /// The number of its body, or of the body that it is.
    pub body: usize,
    /// The part above it, by its place in the list. The world has none.
    pub parent: Option<usize>,
}

impl Session {
    /// All bodies, joints, actuators, rotors, sensors and batteries. Each comes after the
    /// part above it. The bodies come first, in the order of their numbers, so body 3 is
    /// part 3.
    #[must_use]
    pub fn outline(&self) -> Vec<Part> {
        let model = self.simulation.model();
        let mut parts = Vec::new();
        let mut add = |kind, name: &str, number, body, parent| {
            let word = match kind {
                PartKind::Body => "body",
                PartKind::Joint => "joint",
                PartKind::Actuator => "actuator",
                PartKind::Rotor => "rotor",
                PartKind::Sensor => "sensor",
                PartKind::Battery => "battery",
            };
            let path = format!("{word}/{}", segment(name, number));
            let name = if name.is_empty() { format!("@{number}") } else { name.to_owned() };
            parts.push(Part { kind, name, path, body, parent });
        };
        for (number, body) in model.bodies().iter().enumerate() {
            let name = if number == 0 { "world" } else { model.body_name(number) };
            add(PartKind::Body, name, number, number, (number > 0).then_some(body.parent));
        }
        for (number, joint) in model.joints().iter().enumerate() {
            add(PartKind::Joint, model.joint_name(number), number, joint.body, Some(joint.body));
        }
        for number in 0..model.actuators().len() {
            let body = actuated(model, number);
            add(PartKind::Actuator, model.actuator_name(number), number, body, Some(body));
        }
        for (number, rotor) in model.rotors().iter().enumerate() {
            add(PartKind::Rotor, model.rotor_name(number), number, rotor.body, Some(rotor.body));
        }
        for number in 0..model.sensors().len() {
            let body = sensing(model, number);
            add(PartKind::Sensor, model.sensor_name(number), number, body, Some(body));
        }
        for number in 0..model.batteries().len() {
            add(PartKind::Battery, model.battery_name(number), number, 0, Some(0));
        }
        parts
    }
}

/// The body on which an actuator acts, or the world if it acts on none.
fn actuated(model: &Model<f64>, actuator: usize) -> usize {
    if let Some(rotor) = model.rotors().iter().find(|rotor| rotor.actuator == actuator) {
        return rotor.body;
    }
    match model.actuators()[actuator].target {
        Target::Nothing | Target::Tendon(_) => 0,
        Target::Body(body) => body,
        Target::Joint { joint, .. } => model.joints()[joint].body,
        Target::Site(site) | Target::SiteAgainst { site, .. } => site.body,
    }
}

/// The body that carries a sensor, or what it measures. The world if it is neither.
fn sensing(model: &Model<f64>, sensor: usize) -> usize {
    match model.sensors()[sensor].target {
        SensorTarget::Site { site, .. } | SensorTarget::SiteInZone { site, .. } => site.body,
        SensorTarget::Body(body) => body,
        SensorTarget::Joint(joint) => model.joints()[joint].body,
        SensorTarget::Rotor(rotor) => model.rotors()[rotor].body,
        SensorTarget::Actuator(number) => actuated(model, number),
        _ => 0,
    }
}
