//! The mass of an aircraft, its centre and its inertia, as `docs/notes/jsbsim-mass.md`
//! describes them.

use rustaerial_math::{SymMat3, Vec3};
use rustaerial_model::{MassError, MassProperties};

use super::read::{contents, first, location, measure, measure_or};
use super::units::Quantity;
use crate::document::Element;
use crate::report::Report;

const INCH: f64 = 0.0254;
const MOMENTS: [&str; 6] = ["ixx", "iyy", "izz", "ixy", "ixz", "iyz"];

/// A part of the aircraft.
#[derive(Clone, Copy, Default)]
struct Part {
    mass: f64,
    /// Its centre in the drawing.
    place: Vec3<f64>,
    /// Its inertia about its centre.
    own: SymMat3<f64>,
}

/// The masses of an aircraft.
#[derive(Default)]
pub(super) struct Masses {
    /// All together, with the centre at the origin of the body.
    pub total: MassProperties<f64>,
    /// Where that is in the drawing.
    pub center: Vec3<f64>,
    /// Without point masses and tanks, in kg.
    empty: f64,
    /// The mass and the place of each point mass.
    points: Vec<(f64, Vec3<f64>)>,
}

/// Reads the `mass_balance`, and the tanks of the `propulsion`.
pub(super) fn read(
    section: Element<'_>,
    propulsion: Option<Element<'_>>,
    report: &mut Report,
) -> Masses {
    let elements = contents(section);
    let empty = first(&elements, "emptywt").and_then(|e| measure(e, Quantity::Mass, report));
    let mut empty = Part {
        mass: empty.unwrap_or_default(),
        own: moments(section, &elements, report),
        ..Part::default()
    };
    let mut points = Vec::new();
    for element in &elements {
        match element.name() {
            // Of the places, the last counts.
            "location" if element.value("name").is_some_and(|name| name.trim() == "CG") => {
                empty.place = location(*element, report);
            }
            "location" => {
                let text = "only the location 'CG' counts here, so this has no effect";
                report.warn(*element, text);
            }
            "pointmass" => points.push(point_mass(*element, report)),
            "emptywt" | "documentation" | "description" | "property" => {}
            name if MOMENTS.contains(&name) => {}
            _ => report.warn(*element, "a mass balance does not have this, so it has no effect"),
        }
    }
    let tanks = propulsion.map_or_default(contents);
    let tanks = tanks.into_iter().filter(|element| element.name() == "tank");
    let tanks: Vec<_> = tanks.map(|element| tank(element, report)).collect();

    let parts = || std::iter::once(&empty).chain(&points).chain(&tanks);
    let mass: f64 = parts().map(|part| part.mass).sum();
    if mass <= 0.0 {
        report.error(section, "the aircraft needs a mass above zero, in 'emptywt' or 'pointmass'");
        return Masses::default();
    }
    let sum = parts().fold(Vec3::ZERO, |sum, part| sum + part.place * part.mass);
    let center = sum * (1.0 / mass);
    let mut tensor = SymMat3::ZERO;
    for Part { mass, place, own } in parts() {
        // The axes of the drawing point back and right.
        let arm = Vec3::new(center.x - place.x, center.y - place.y, place.z - center.z);
        let square = arm.dot(arm);
        tensor.xx += own.xx + mass * (square - arm.x * arm.x);
        tensor.yy += own.yy + mass * (square - arm.y * arm.y);
        tensor.zz += own.zz + mass * (square - arm.z * arm.z);
        tensor.xy += own.xy - mass * arm.x * arm.y;
        tensor.xz += own.xz - mass * arm.x * arm.z;
        tensor.yz += own.yz - mass * arm.y * arm.z;
    }
    let total = MassProperties::from_tensor(mass, Vec3::ZERO, tensor);
    if total.check() == Err(MassError::Triangle) {
        let text = "one moment of inertia is larger than the sum of the others, which no real \
                    body has; it is used as it is, as in JSBSim";
        report.warn(section, text);
    }
    let points = points.iter().map(|part| (part.mass, part.place)).collect();
    Masses { total, center, empty: empty.mass, points }
}

/// The inertia that the elements `ixx` to `iyz` of an element give.
fn moments(around: Element<'_>, elements: &[Element<'_>], report: &mut Report) -> SymMat3<f64> {
    let [xx, yy, zz, xy, xz, yz] = MOMENTS.map(|name| {
        let moment = first(elements, name);
        moment.and_then(|e| measure(e, Quantity::Inertia, report)).unwrap_or_default()
    });
    // Unless the file says otherwise, the products of inertia are the sums of mass times x
    // times y, and of mass times y times z, but minus that of mass times x times z.
    let is_negated = around.value("negated_crossproduct_inertia").is_none_or(|v| v != "false");
    let sign = if is_negated { -1.0 } else { 1.0 };
    SymMat3 { xx, yy, zz, xy: -sign * xy, xz: sign * xz, yz: sign * yz }
}

fn point_mass(element: Element<'_>, report: &mut Report) -> Part {
    let parts: Vec<_> = element.children().collect();
    let weight = first(&parts, "weight");
    if weight.is_none() {
        report.error(element, "the point mass needs a <weight>");
    }
    let mass = weight.and_then(|e| measure(e, Quantity::Mass, report)).unwrap_or_default();
    let place = first(&parts, "location");
    if place.is_none() {
        report.error(element, "the point mass needs a <location>");
    }
    let place = place.map_or_default(|e| location(e, report));
    let own = match first(&parts, "form") {
        Some(form) => shape(form, mass, report),
        None => moments(element, &parts, report),
    };
    Part { mass, place, own }
}

/// The inertia of a mass with a shape.
fn shape(form: Element<'_>, mass: f64, report: &mut Report) -> SymMat3<f64> {
    let parts: Vec<_> = form.children().collect();
    let mut size = |name| {
        let size = first(&parts, name).and_then(|e| measure(e, Quantity::Length, report));
        size.unwrap_or_default()
    };
    let (radius, length) = (size("radius"), size("length"));
    let (radius, length) = (radius * radius, length * length);
    let (along, across) = match form.value("shape").map(str::trim) {
        Some("tube") => (radius, (6.0 * radius + length) / 12.0),
        Some("cylinder") => (radius / 2.0, (3.0 * radius + length) / 12.0),
        Some("sphere") => (radius * 2.0 / 3.0, radius * 2.0 / 3.0),
        Some("ball") => (radius * 0.4, radius * 0.4),
        _ => {
            let text = "the shape must be 'tube', 'cylinder', 'sphere' or 'ball'";
            report.error_at(form, "shape", text);
            (0.0, 0.0)
        }
    };
    SymMat3::diagonal(Vec3::new(along, across, across) * mass)
}

/// A tank with what is in it at the start.
fn tank(element: Element<'_>, report: &mut Report) -> Part {
    let parts = contents(element);
    let mut weight = |name| {
        let weight = first(&parts, name).and_then(|e| measure(e, Quantity::Mass, report));
        weight.unwrap_or_default()
    };
    let (mass, capacity) = (weight("contents"), weight("capacity"));
    if mass > capacity {
        let wrong = first(&parts, "contents").unwrap_or(element);
        report.error(wrong, "the contents of the tank are more than its capacity");
        return Part::default();
    }
    let Some(full) = first(&parts, "location") else {
        report.error(element, "the tank needs a <location>");
        return Part::default();
    };
    let share = if capacity > 0.0 { mass / capacity } else { 0.0 };
    let full = location(full, report);
    let drain = first(&parts, "drain_location").map_or(full, |e| location(e, report));
    let place = drain + (full - drain) * share;
    let radius = first(&parts, "radius");
    let radius = radius.and_then(|e| measure_or(e, Quantity::Length, INCH, report));
    let radius = radius.unwrap_or_default();

    let Some(grain) = first(&parts, "grain_config") else {
        let factor = first(&parts, "inertia_factor");
        let factor = factor.and_then(|e| super::read::number(e, report)).unwrap_or(1.0);
        let own = SymMat3::diagonal(Vec3::splat(0.4 * mass * factor * radius * radius));
        return Part { mass, place, own };
    };
    let sizes = contents(grain);
    let mut size = |name| {
        let size = first(&sizes, name);
        size.and_then(|e| measure_or(e, Quantity::Length, INCH, report)).unwrap_or_default()
    };
    let (length, bore) = (size("length"), size("bore_diameter") / 2.0);
    let outer = radius * radius;
    let (inner, length) = match grain.value("type").map(str::trim) {
        // The bore grows from inside.
        Some("CYLINDRICAL") => (outer - (outer - bore * bore) * share, length),
        Some("ENDBURNING") => (0.0, length * share),
        kind => {
            if kind == Some("FUNCTION") {
                let text = "the inertia of this fuel is left out, because functions for it are \
                            not supported yet; add-engine-library brings them";
                report.warn(grain, text);
            } else {
                let text = "the type must be 'CYLINDRICAL', 'ENDBURNING' or 'FUNCTION'";
                report.error_at(grain, "type", text);
            }
            return Part { mass, place, own: SymMat3::ZERO };
        }
    };
    let (along, across) = (outer + inner, (3.0 * (outer + inner) + length * length) / 12.0);
    Part { mass, place, own: SymMat3::diagonal(Vec3::new(along / 2.0, across, across) * mass) }
}

impl Masses {
    /// The masses and places of the parts, with the names and units of JSBSim.
    pub(super) fn named(&self) -> Vec<(String, &'static str, f64)> {
        const POUND: f64 = 0.453_592_37;
        let mut named = vec![("inertia/empty-weight-lbs".into(), "lbf", self.empty / POUND)];
        for (number, (mass, place)) in self.points.iter().enumerate() {
            let mut name = |name, unit, value| {
                named.push((format!("inertia/pointmass-{name}[{number}]"), unit, value));
            };
            name("weight-lbs", "lbf", mass / POUND);
            name("location-X-inches", "in", place.x / INCH);
            name("location-Y-inches", "in", place.y / INCH);
            name("location-Z-inches", "in", place.z / INCH);
        }
        named
    }
}
