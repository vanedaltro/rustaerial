//! An aircraft of JSBSim, or only its aerodynamics, as a part of another model.

use rustaerial_math::Vec3;
use rustaerial_model::BodyHandle;
use rustaerial_model::aircraft::{AircraftSpec, Geometry};

use super::{Compiler, aerodynamics, function, metrics, properties, read_sections, sections};
use crate::document::Element;
use crate::files::Files;
use crate::report::Report;

/// Reads the sections of an aircraft that are not about its mass, which is that of the body. The
/// result has no name, and is for the world. `origin` is where the body has its own in the
/// drawing, and `timestep` that of the model in seconds.
pub(crate) fn read_aircraft(
    element: Element<'_>,
    origin: Vec3<f64>,
    timestep: f64,
    files: &dyn Files,
    report: &mut Report,
) -> AircraftSpec {
    let sections = sections(element, report);
    if let Some(mass) = sections.get("mass_balance") {
        report.error(*mass, "the mass is that of the body, so it stands in its <inertial>");
    }
    for section in sections.values() {
        if section.attribute("file").is_some() {
            let text = "only an aircraft of JSBSim can have a section in another file; put what \
                        it holds here";
            report.error_at(*section, "file", text);
        }
    }
    let metrics = sections.get("metrics");
    let mut geometry = metrics.map_or_default(|element| metrics::read(*element, report));
    geometry.body_origin = origin;
    let aircraft = AircraftSpec::new("", BodyHandle::WORLD, geometry);
    let mut compiler = Compiler::new(aircraft, timestep, files, report);
    read_sections(element, &sections, &mut compiler, |compiler| {
        properties::read_starts(element, &mut compiler.aircraft.properties, compiler.report);
        properties::read_controls(element, &mut compiler.aircraft.properties, compiler.report);
    });
    compiler.aircraft
}

/// Reads `aerodynamics` that can also have `metrics`. The result has no name, and is for the
/// world.
///
/// With SI units, forces are in newtons, torques in newton metres, the names of values in
/// SI units count too, and places are along the axes of the body. The origin is that of the
/// body in both cases.
pub(crate) fn read(
    section: Element<'_>,
    is_si: bool,
    files: &dyn Files,
    report: &mut Report,
) -> AircraftSpec {
    let sizes: Vec<_> = section.children_named("metrics").collect();
    if let Some(second) = sizes.get(1) {
        report.error(*second, "aerodynamics can have only one <metrics>");
    }
    let mut geometry = Geometry::default();
    if let Some(element) = sizes.first() {
        if is_si {
            for size in element.children() {
                let is_number = !matches!(size.name(), "description" | "documentation");
                if is_number && size.value("unit").is_none() {
                    let text = "attribute 'unit' is missing, such as M or M2; only with \
                                units=\"jsbsim\" can it be left out";
                    report.error(size, text);
                }
            }
        }
        geometry = metrics::read(*element, report);
    }
    if is_si {
        // JSBSim measures places to the rear and to the right.
        for place in
            [&mut geometry.reference_point, &mut geometry.eye_point, &mut geometry.visual_point]
        {
            (place.x, place.y) = (-place.x, -place.y);
        }
    }
    let aircraft = AircraftSpec::new("", BodyHandle::WORLD, geometry);
    // Nothing in it needs the timestep.
    let mut compiler = Compiler::new(aircraft, 0.0, files, report);
    compiler.functions.is_si = is_si;
    let parts: Vec<_> = section.children().collect();
    properties::read_parts(&parts, &mut compiler.aircraft.properties, compiler.report);
    function::announce(&parts, &mut compiler);
    aerodynamics::read(section, &mut compiler);
    function::finish_names(section, &mut compiler);
    compiler.aircraft
}
