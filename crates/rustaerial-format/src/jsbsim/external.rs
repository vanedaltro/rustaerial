//! Other forces from outside, such as a parachute, as `docs/notes/jsbsim-ground.md`
//! describes them.

use rustaerial_math::Vec3;
use rustaerial_model::aircraft::{
    ExternalForceSpec, ExternalFrame, Operation, Program, Properties,
};

use super::read::{contents, first, location, number};
use super::{Compiler, FOOT, POUND_FORCE, function};
use crate::document::Element;
use crate::report::Report;

/// A force or moment whose function is not read yet.
pub(super) struct Force<'a> {
    element: Element<'a>,
    spec: ExternalForceSpec,
    function: Option<Element<'a>>,
    /// Whether its axes are known here.
    has_effect: bool,
}

/// Reads all forces but not their functions, and gives names to their numbers, because
/// functions can use them.
pub(super) fn declare<'a>(
    section: Element<'a>,
    properties: &mut Properties,
    report: &mut Report,
) -> Vec<Force<'a>> {
    let mut forces = Vec::new();
    for element in contents(section) {
        match element.name() {
            "force" | "moment" => {
                let force = force(element, report);
                properties.name_external(&force.spec, force.function.is_none());
                forces.push(force);
            }
            "function" | "property" | "documentation" | "description" => {}
            _ => {
                let text = "external reactions do not have this, so it has no effect";
                report.warn(element, text);
            }
        }
    }
    // Their functions run in this order.
    forces.sort_by_key(|force| force.element.name() == "moment");
    forces
}

/// Reads the functions of the section, when all names are known.
pub(super) fn read(section: Element<'_>, forces: Vec<Force<'_>>, compiler: &mut Compiler<'_>) {
    let mut program = Program::default();
    for element in contents(section) {
        if element.name() == "function" {
            function::compile(element, &mut program, compiler);
        }
    }
    for Force { mut spec, function, has_effect, .. } in forces {
        if let Some(function) = function {
            // What is wrong with it is reported.
            let Some(size) = function::compile(function, &mut program, compiler) else { continue };
            let pound = if spec.place.is_some() { POUND_FORCE } else { POUND_FORCE * FOOT };
            let registers = &mut compiler.aircraft.registers;
            let pound = registers.constant(pound);
            spec.size = Some(program.compute(registers, Operation::Multiply, &[size, pound]));
        }
        if has_effect {
            compiler.aircraft.add_external(&spec);
        }
    }
    compiler.aircraft.external.program = program;
}

fn force<'a>(element: Element<'a>, report: &mut Report) -> Force<'a> {
    let is_force = element.name() == "force";
    let parts: Vec<_> = element.children().collect();
    let name = element.value("name").unwrap_or_default().trim().to_owned();
    if name.is_empty() {
        report.error(element, "it needs a name");
    }
    let mut has_effect = true;
    let frame = match element.value("frame").map(str::trim) {
        Some("BODY") => ExternalFrame::Body,
        Some("LOCAL") => ExternalFrame::Local,
        Some("WIND") => ExternalFrame::Wind,
        Some("INERTIAL") => {
            let text = "axes that do not turn with the Earth are not simulated yet, so this has no \
                        effect; add-planet-model brings them";
            report.warn_at(element, "frame", text);
            has_effect = false;
            ExternalFrame::Body
        }
        None => {
            report.warn(element, "without a 'frame', its direction is along the axes of the body");
            ExternalFrame::Body
        }
        Some(frame) => {
            let text = format!(
                "the frame '{frame}' is not known, so this has that of the body; use BODY, LOCAL, \
                 WIND or INERTIAL"
            );
            report.warn_at(element, "frame", text);
            ExternalFrame::Body
        }
    };
    let place = first(&parts, "location");
    if is_force && place.is_none() {
        report.warn(element, "without a <location>, the force acts at the origin of the drawing");
    }
    let place = place.map_or_default(|e| location(e, report));
    let direction = first(&parts, "direction");
    if direction.is_none() {
        let text = "without a <direction>, this has no effect until something sets one";
        report.warn(element, text);
    }
    let direction = direction.map_or_default(|e| direction_of(e, report));
    for part in &parts {
        let has_it = match part.name() {
            "location" => is_force,
            "direction" | "function" | "documentation" | "description" => true,
            _ => false,
        };
        if !has_it {
            report.warn(
                *part,
                format!("a {} does not have this, so it has no effect", element.name()),
            );
        }
    }
    let spec =
        ExternalForceSpec { name, frame, direction, place: is_force.then_some(place), size: None };
    Force { element, spec, function: first(&parts, "function"), has_effect }
}

/// A direction with length one, with the axes forward, left and up.
fn direction_of(element: Element<'_>, report: &mut Report) -> Vec3<f64> {
    let mut direction = Vec3::ZERO;
    for child in element.children() {
        let (part, sign) = match child.name() {
            "x" => (&mut direction.x, 1.0),
            "y" => (&mut direction.y, -1.0),
            "z" => (&mut direction.z, -1.0),
            _ => {
                report.warn(child, "a direction has only x, y and z, so this has no effect");
                continue;
            }
        };
        *part = number(child, report).unwrap_or_default() * sign;
    }
    let length = direction.norm();
    if length.is_finite() && length > 0.0 { direction * (1.0 / length) } else { Vec3::ZERO }
}
