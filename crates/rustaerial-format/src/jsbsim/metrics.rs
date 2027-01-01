//! The size of an aircraft.

use rustaerial_model::aircraft::Geometry;

use super::read::{contents, location, measure};
use super::units::Quantity;
use crate::document::Element;
use crate::report::Report;

/// Reads the `metrics` section.
pub(super) fn read(section: Element<'_>, report: &mut Report) -> Geometry<f64> {
    let mut geometry = Geometry::default();
    // At most one of each name.
    let mut seen = Vec::new();
    for element in contents(section) {
        let (place, quantity) = match element.name() {
            "wingarea" => (&mut geometry.wing_area, Quantity::Area),
            "wingspan" => (&mut geometry.span, Quantity::Length),
            "chord" => (&mut geometry.chord, Quantity::Length),
            "wing_incidence" => (&mut geometry.incidence, Quantity::Angle),
            "htailarea" => (&mut geometry.tail_area, Quantity::Area),
            "htailarm" => (&mut geometry.tail_arm, Quantity::Length),
            "vtailarea" => (&mut geometry.fin_area, Quantity::Area),
            "vtailarm" => (&mut geometry.fin_arm, Quantity::Length),
            "location" => {
                let place = match element.value("name").unwrap_or_default() {
                    "AERORP" => &mut geometry.reference_point,
                    "EYEPOINT" => &mut geometry.eye_point,
                    "VRP" => &mut geometry.visual_point,
                    name => {
                        let text = format!(
                            "the location '{name}' is not used here; AERORP, EYEPOINT and VRP are"
                        );
                        report.warn_at(element, "name", text);
                        continue;
                    }
                };
                *place = location(element, report);
                continue;
            }
            "documentation" | "description" => continue,
            _ => {
                report.warn(element, "metrics do not have this, so it has no effect");
                continue;
            }
        };
        if seen.contains(&element.name()) {
            report.warn(element, "only the first element of this name counts");
            continue;
        }
        seen.push(element.name());
        *place = measure(element, quantity, report).unwrap_or_default();
    }
    geometry
}
