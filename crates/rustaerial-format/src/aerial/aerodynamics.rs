//! Reads aerodynamics and whole aircraft with the elements of JSBSim, for any body of a
//! MuJoCo model.

use rustaerial_math::Vec3;
use rustaerial_model::BodyHandle;
use rustaerial_model::aircraft::AircraftSpec;

use super::read::{Item, Reader};
use crate::document::Element;
use crate::jsbsim;
use crate::memory::{AIRCRAFT_PART, reserve};

/// How many bytes a point that touches the ground needs in a copy of an aircraft.
const CONTACT: usize = 20_000;

impl<'a> Reader<'_, 'a, '_> {
    pub(super) fn aerodynamics(&mut self, element: Element<'a>) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let is_si = element.value("units") != Some("jsbsim");
        let first = jsbsim::part::read(element, is_si, self.context.files, self.context.report);
        self.add(element, &item, errors, &first);
    }

    pub(super) fn aircraft(&mut self, element: Element<'a>) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        if let Err((part, problem)) = jsbsim::files::reserve(element, self.context.files) {
            self.context.report.error(part, problem);
            return;
        }
        let origin = match item.numbers("origin").as_deref() {
            Some([x, y, z]) => Vec3::new(*x, *y, *z),
            _ => Vec3::ZERO,
        };
        let timestep = self.context.builder.options.timestep;
        let (files, report) = (self.context.files, &mut *self.context.report);
        let first = jsbsim::part::read_aircraft(element, origin, timestep, files, report);
        self.add(element, &item, errors, &first);
    }

    /// Adds an aircraft to each copy of its body.
    fn add(&mut self, element: Element<'a>, item: &Item<'a>, errors: usize, first: &AircraftSpec) {
        let size = size_of(first);
        for (body, affixes) in self.targets(element, item, "body") {
            if !self.context.count(element) {
                return;
            }
            // A small file can copy a large table many thousand times.
            if let Err(problem) = reserve(self.context.files, size, 1) {
                self.context.report.error(element, problem);
                return;
            }
            let name = self.name("aircraft", element, &affixes);
            let Some(&body) = self.handles.get(body) else { continue };
            if body == BodyHandle::WORLD {
                let text = "the world does not move, so nothing can fly with it";
                self.context.report.error_at(element, "body", text);
                return;
            }
            let origin = self.origin(element, errors, item);
            self.context.origins.aircraft.push(origin);
            self.context.builder.add_aircraft(AircraftSpec { name, body, ..first.clone() });
        }
    }
}

/// How many bytes a copy needs.
fn size_of(aircraft: &AircraftSpec) -> usize {
    let aerodynamics = &aircraft.aerodynamics;
    let layers = aircraft.tables.tables.iter().flatten();
    let numbers = layers.map(|layer| layer.rows.len() + layer.columns.len() + layer.values.len());
    let parts = aircraft.registers.contents().len()
        + aircraft.properties.stored().len()
        + aircraft.control.program.instructions.len()
        + 2 * aircraft.control.memory.len()
        + aerodynamics.program.instructions.len()
        + aircraft.ground.program.instructions.len()
        + aircraft.external.program.instructions.len()
        + aerodynamics.after.instructions.len()
        + numbers.sum::<usize>();
    parts * AIRCRAFT_PART + aircraft.ground.contacts.len() * CONTACT
}
