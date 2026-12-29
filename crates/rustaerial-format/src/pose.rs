//! Positions and attitudes, in the ways in which MuJoCo writes them.
//!
//! Adapted from `ResolveOrientation` and `mjuu_z2quat` of MuJoCo 4.2.0, see
//! THIRD-PARTY.md.

use rustaerial_math::{Mat3, Quat, Vec3};

use crate::document::Element;
use crate::report::Report;
use crate::settings::Settings;
use crate::value::Layers;

/// Vectors shorter than this have no direction. MuJoCo's `mjEPS`.
const SHORTEST: f64 = 1e-14;

/// The attributes that give an attitude. An element can have one of them.
const ATTITUDES: [&str; 5] = ["quat", "axisangle", "xyaxes", "zaxis", "euler"];

/// Where something is in what is around it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Pose {
    pub position: Vec3<f64>,
    /// Length one.
    pub attitude: Quat<f64>,
}

impl Pose {
    pub(crate) const HERE: Self = Self { position: Vec3::ZERO, attitude: Quat::IDENTITY };

    /// Reads `pos` and the attitude of an element.
    pub(crate) fn read(layers: &Layers<'_>, settings: &Settings, report: &mut Report) -> Self {
        let position = layers.numbers("pos", report).map_or(Vec3::ZERO, Vec3::from_array);
        Self { position, attitude: attitude(layers, settings, report).unwrap_or(Quat::IDENTITY) }
    }

    /// A point of this frame, as seen from around it.
    pub(crate) fn point(&self, point: Vec3<f64>) -> Vec3<f64> {
        self.position + self.attitude.rotate(point)
    }

    /// A pose in this frame, as seen from around it.
    pub(crate) fn then(&self, inner: Self) -> Self {
        let attitude = (self.attitude * inner.attitude).normalized();
        Self { position: self.point(inner.position), attitude }
    }
}

/// Reports a position that is infinite, which MuJoCo allows.
pub(crate) fn check_position(position: Vec3<f64>, element: Element<'_>, report: &mut Report) {
    if !position.is_finite() {
        report.error_at(element, "pos", "the position must be finite");
    }
}

/// The attitude of an element, if it or its defaults give one. The strongest
/// layer that has any of the attributes decides.
pub(crate) fn attitude(
    layers: &Layers<'_>,
    settings: &Settings,
    report: &mut Report,
) -> Option<Quat<f64>> {
    let mut found = None;
    for &element in layers.elements() {
        let layer = Layers::only(element);
        let mut given = ATTITUDES.into_iter().filter(|name| layer.has(name));
        let Some(name) = given.next() else { continue };
        if let Some(second) = given.next() {
            let text = format!("only one of '{name}' and '{second}' can give the attitude");
            report.error_at(element, second, text);
            continue;
        }
        let attitude = match name {
            "quat" => layer.numbers(name, report).map(from_quaternion),
            "axisangle" => layer.numbers(name, report).map(|[x, y, z, angle]| {
                let axis = direction(Vec3::new(x, y, z), "the axis is too short")?;
                Ok(Quat::from_axis_angle(axis, settings.angle(angle)))
            }),
            "xyaxes" => layer.numbers(name, report).map(from_axes),
            "zaxis" => layer.numbers(name, report).map(|z| from_z(Vec3::from_array(z))),
            _ => layer.numbers(name, report).map(|angles| Ok(euler(angles, settings))),
        };
        match attitude {
            // Infinite numbers are allowed in MuJoCo, but not here.
            Some(Ok(attitude)) if attitude.is_finite() => found = Some(attitude),
            Some(Ok(_)) => report.error_at(element, name, "the attitude must be finite"),
            Some(Err(problem)) => report.error_at(element, name, problem),
            None => {}
        }
    }
    found
}

fn direction(vector: Vec3<f64>, problem: &'static str) -> Result<Vec3<f64>, &'static str> {
    let length = vector.norm();
    if length < SHORTEST { Err(problem) } else { Ok(vector * (1.0 / length)) }
}

fn from_quaternion(elements: [f64; 4]) -> Result<Quat<f64>, &'static str> {
    let quaternion = Quat::from_array(elements);
    if quaternion.norm() < SHORTEST {
        return Err("a quaternion must not be zero");
    }
    Ok(quaternion.normalized())
}

/// From the x axis and one that shows to the side of y.
fn from_axes([a, b, c, d, e, f]: [f64; 6]) -> Result<Quat<f64>, &'static str> {
    let x = direction(Vec3::new(a, b, c), "the x axis is too short")?;
    let y = Vec3::new(d, e, f);
    let y = direction(y - x * x.dot(y), "the y axis is too short or along the x axis")?;
    Ok(Quat::from_matrix(Mat3::from_rows(x, y, x.cross(y)).transpose()))
}

/// The shortest turn that takes the z axis to this direction.
pub(crate) fn from_z(z: Vec3<f64>) -> Result<Quat<f64>, &'static str> {
    let z = direction(z, "the z axis is too short")?;
    let across = Vec3::new(-z.y, z.x, 0.0);
    let sine = across.norm();
    // Along z, every axis across it gives a shortest turn. MuJoCo takes x.
    let axis = if sine < 1e-10 { Vec3::new(1.0, 0.0, 0.0) } else { across * (1.0 / sine) };
    Ok(Quat::from_axis_angle(axis, sine.atan2(z.z)))
}

/// Three turns, one after the other.
pub(crate) fn euler(angles: [f64; 3], settings: &Settings) -> Quat<f64> {
    let mut attitude = Quat::IDENTITY;
    for (angle, axis) in angles.into_iter().zip(settings.euler_axes) {
        let unit = |letter| if axis.eq_ignore_ascii_case(&letter) { 1.0 } else { 0.0 };
        let direction = Vec3::new(unit('x'), unit('y'), unit('z'));
        let turn = Quat::from_axis_angle(direction, settings.angle(angle));
        // Small letters are axes that have turned already, capitals are fixed.
        attitude = if axis.is_ascii_lowercase() { attitude * turn } else { turn * attitude };
    }
    attitude
}
