//! What a file does not say: guesses with their reasons, or what somebody wrote. Both have
//! the same form, so that a guess can be shown, changed and confirmed.

use serde::{Deserialize, Serialize};

use crate::Unit;

/// How much speaks for a guess.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Confidence {
    /// Something speaks for it, and something for another answer.
    #[default]
    Low,
    /// It is probably right.
    Medium,
    /// Everything that was looked at speaks for it.
    High,
}

/// What nobody guessed was written by a person, who does not have to confirm it.
fn yes() -> bool {
    true
}

/// The unit of a file that does not say it, or says a wrong one.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct UnitChoice {
    /// What one unit of length in the file is.
    pub length: Unit,
    /// Whether somebody agreed. Without that it has no effect.
    #[serde(default = "yes")]
    pub confirmed: bool,
    /// Why it was guessed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reason: String,
}

/// Which way a rotor turns, seen from where its thrust points to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Spin {
    /// Clockwise.
    Cw,
    /// Against the clock.
    Ccw,
}

/// A rotor.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rotor {
    /// What it is called in the model.
    pub name: String,
    /// The path of its propeller. The rotor moves with the body that this part is in.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    /// Its middle, in m in the axes of the file.
    pub position: [f64; 3],
    /// Where its thrust points to, in the axes of the file. It can have any length.
    pub axis: [f64; 3],
    /// Which way it turns.
    pub spin: Spin,
    /// The diameter of the circle that its blades reach, in m.
    pub diameter: f64,
    /// Its thrust coefficient. A usual one is taken if there is none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ct: Option<f64>,
    /// Its power coefficient. A usual one is taken if there is none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cp: Option<f64>,
    /// The most thrust that can be asked for, in N. Without it, all together can lift
    /// twice the weight.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_thrust: Option<f64>,
    /// The inertia of all that turns about its axis, in kg·m². It is also part of the
    /// inertia of the body.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub inertia: Option<f64>,
    /// Whether somebody agreed. Without that it has no effect.
    #[serde(default = "yes")]
    pub confirmed: bool,
    /// How much speaks for it, if it was guessed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confidence: Option<Confidence>,
    /// Why it was guessed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reason: String,
}

/// How two parts move against each other.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum JointKind {
    /// It turns about an axis.
    Hinge,
    /// It moves along an axis.
    Slide,
}

/// A joint. Everything in its part moves.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Joint {
    /// What it is called in the model.
    pub name: String,
    /// How it moves.
    pub kind: JointKind,
    /// The paths of the parts that move, each with all parts in it.
    pub parts: Vec<String>,
    /// A place on its axis, in m in the axes of the file.
    pub position: [f64; 3],
    /// The direction of its axis, in the axes of the file. It can have any length.
    pub axis: [f64; 3],
    /// The smallest and the largest angle in rad or way in m, seen from the place that the
    /// file has.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub range: Option<[f64; 2]>,
    /// Whether somebody agreed. Without that it has no effect.
    #[serde(default = "yes")]
    pub confirmed: bool,
    /// How much speaks for it, if it was guessed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confidence: Option<Confidence>,
    /// Why it was guessed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reason: String,
}

/// What a sensor measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum SensorKind {
    /// An accelerometer and a gyroscope.
    Imu,
    /// The magnetic field.
    Magnetometer,
    /// The pressure of the air.
    Barometer,
    /// Position and velocity.
    Gps,
    /// The distance along its z axis.
    Rangefinder,
    /// A picture. The camera looks along its z axis.
    Camera,
}

/// A sensor.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sensor {
    /// What it is called in the model.
    pub name: String,
    /// What it measures.
    pub kind: SensorKind,
    /// The path of a part that it moves with. Without one it is on the main body.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    /// Where it is, in m in the axes of the file.
    pub position: [f64; 3],
    /// The direction of its z axis, in the axes of the file. Without one, its axes are
    /// those of the vehicle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<[f64; 3]>,
    /// Whether somebody agreed. Without that it has no effect.
    #[serde(default = "yes")]
    pub confirmed: bool,
    /// How much speaks for it, if it was guessed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub confidence: Option<Confidence>,
    /// Why it was guessed.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub reason: String,
}
