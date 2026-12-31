//! What parts are for, and sensors, mostly from names.

use super::rotors::Found;
use super::words::Meaning;
use super::{Thing, bounds};
use crate::{Assembly, AxesSettings, Confidence, PartSettings, Role, Sensor, SensorKind};

/// Propellers, motors and batteries.
pub(super) fn roles(assembly: &Assembly, things: &[Thing], rotors: &Found) -> Vec<PartSettings> {
    let batteries = things.iter().filter(|own| own.meaning == Some(Meaning::Battery));
    let reason = "its name says that it is a battery";
    let batteries = batteries.map(|own| (own.owner, Role::Battery, reason.to_owned()));
    let role = |role| move |(part, reason): &(usize, String)| (*part, role, reason.clone());
    let mut all: Vec<(usize, Role, String)> = rotors
        .propellers
        .iter()
        .map(role(Role::Propeller))
        .chain(rotors.motors.iter().map(role(Role::Motor)))
        .chain(batteries)
        .collect();
    // Each part once, in the order of the file. The first reason counts.
    all.sort_by_key(|own| own.0);
    all.dedup_by_key(|own| own.0);
    let settings = all.into_iter().map(|(part, role, reason)| PartSettings {
        path: assembly.parts[part].path.clone(),
        role: Some(role),
        reason,
        ..PartSettings::default()
    });
    settings.collect()
}

/// The most sensors that are suggested. No vehicle has more.
const MOST: usize = 32;

/// Sensors and cameras, in the middle of the parts with their names.
pub(super) fn sensors(assembly: &Assembly, things: &[Thing], axes: &AxesSettings) -> Vec<Sensor> {
    let mut found: Vec<Sensor> = Vec::new();
    let mut seen = Vec::new();
    for thing in things {
        // What it looks along, if not along the axes of the vehicle.
        let (kind, name, axis) = match thing.meaning {
            Some(Meaning::Gps) => (SensorKind::Gps, "gps", None),
            Some(Meaning::Imu) => (SensorKind::Imu, "imu", None),
            Some(Meaning::Barometer) => (SensorKind::Barometer, "barometer", None),
            Some(Meaning::Magnetometer) => (SensorKind::Magnetometer, "magnetometer", None),
            Some(Meaning::Rangefinder) => {
                (SensorKind::Rangefinder, "rangefinder", Some(-axes.up.vector()))
            }
            Some(Meaning::Camera) => (SensorKind::Camera, "camera", Some(axes.front.vector())),
            _ => continue,
        };
        if seen.contains(&thing.owner) || seen.len() == MOST {
            continue;
        }
        seen.push(thing.owner);
        let Some([low, high]) = bounds(assembly, thing.owner) else { continue };
        let center = ((low + high) * 0.5).to_array();
        let number = found.iter().filter(|own| own.kind == kind).count() + 1;
        let looks = match kind {
            SensorKind::Camera => "; it is taken to look ahead",
            SensorKind::Rangefinder => "; it is taken to look down",
            _ => "",
        };
        found.push(Sensor {
            name: if number == 1 { name.into() } else { format!("{name}_{number}") },
            kind,
            part: Some(assembly.parts[thing.owner].path.clone()),
            position: center.map(|side| super::rotors::tidy(side, 1e-5)),
            axis: axis.map(|axis| axis.to_array().map(|side| side + 0.0)),
            confirmed: false,
            confidence: Some(Confidence::Medium),
            reason: format!("the name of '{}' says it{looks}", assembly.parts[thing.owner].name),
        });
    }
    found
}
