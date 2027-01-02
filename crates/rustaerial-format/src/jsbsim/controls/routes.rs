//! Waypoints and angles.

use std::f64::consts::PI;

use rustaerial_model::aircraft::{Logic, Operation as O, Register};

use super::Kind;
use super::component::Component;

pub(super) const KINDS: &[Kind] = &[
    Kind { name: "angle", numbers: &[], read: angle },
    Kind { name: "waypoint_heading", numbers: &[], read: heading },
    Kind { name: "waypoint_distance", numbers: &[], read: distance },
];

/// A degree in radians as these components of JSBSim have it. It is 3e-8 of its size too large,
/// which is 20 cm on the way to a waypoint 7000 km away. It also puts 90 degrees just beyond the
/// pole.
const DEGREE: f64 = 0.017_453_293;

const FOOT: f64 = 0.3048;

/// The angle from `source_angle` to `target_angle` on the shorter side.
fn angle(component: &mut Component<'_, '_, '_>) -> Option<()> {
    component.allow(&["source_angle", "target_angle"]);
    let (source, target) =
        (in_radians(component, "source_angle"), in_radians(component, "target_angle"));
    let unit = unit(component, &[("RAD", 1.0), ("DEG", 180.0 / PI)]);
    let [(sin, cos), (other_sin, other_cos)] = [source?, target?]
        .map(|angle| [O::Sine, O::Cosine].map(|part| component.compute(part, &[angle])).into());
    // JSBSim takes the arc cosine of the second number here, which near zero and half a turn is
    // only exact to 1e-8.
    let mut products = |operation, pairs: [[Register; 2]; 2]| {
        let both = pairs.map(|pair| component.compute(O::Multiply, &pair));
        component.compute(operation, &both)
    };
    let across = products(O::Subtract, [[cos, other_sin], [other_cos, sin]]);
    let along = products(O::Add, [[cos, other_cos], [sin, other_sin]]);
    let angle = component.compute(O::ArcTangent, &[across, along]);
    finish(component, angle, unit?)
}

/// The direction from one place to another.
fn heading(component: &mut Component<'_, '_, '_>) -> Option<()> {
    let unit = unit(component, &[("RAD", 1.0), ("DEG", 180.0 / PI)]);
    let heading = way(component, Logic::Heading)?;
    finish(component, heading, unit?)
}

/// How far that is.
fn distance(component: &mut Component<'_, '_, '_>) -> Option<()> {
    let unit = unit(component, &[("FT", 1.0 / FOOT), ("M", 1.0)]);
    let distance = way(component, Logic::Distance)?;
    finish(component, distance, unit?)
}

fn way(component: &mut Component<'_, '_, '_>, logic: Logic) -> Option<Register> {
    const PLACES: [&str; 4] =
        ["source_latitude", "source_longitude", "target_latitude", "target_longitude"];
    component.allow(&PLACES);
    let [a, b, c, d] = PLACES.map(|name| in_radians(component, name));
    let row = component.row(&[a?, b?, c?, d?]);
    Some(component.compute(O::Logic(logic), &[row]))
}

/// The value of the property in the part with this name.
fn in_radians(component: &mut Component<'_, '_, '_>, name: &str) -> Option<Register> {
    let Some(part) = component.part(name) else {
        component.error(component.element, format!("it needs a <{name}>"));
        return None;
    };
    let value = component.property(part)?;
    match part.value("unit").map(str::trim) {
        Some("DEG") => {
            let degree = component.constant(DEGREE);
            return Some(component.compute(O::Multiply, &[value, degree]));
        }
        None | Some("RAD") => {}
        Some(other) => {
            let text =
                format!("the unit '{other}' is not known, so it counts as RAD; use DEG or RAD");
            component.warn(part, text);
        }
    }
    Some(value)
}

/// The factor for the unit of the result. The first one counts if none is given.
fn unit(component: &mut Component<'_, '_, '_>, units: &[(&str, f64); 2]) -> Option<f64> {
    let element = component.element;
    let Some(unit) = element.value("unit").map(str::trim).filter(|unit| !unit.is_empty()) else {
        return Some(units[0].1);
    };
    let found = units.iter().find(|(name, _)| *name == unit);
    if found.is_none() {
        let text = format!("unknown unit '{unit}'; use {} or {}", units[0].0, units[1].0);
        component.error(element, text);
    }
    found.map(|(_, factor)| *factor)
}

fn finish(component: &mut Component<'_, '_, '_>, value: Register, factor: f64) -> Option<()> {
    let factor = component.constant(factor);
    let value = component.compute(O::Multiply, &[value, factor]);
    component.finish(value)
}
