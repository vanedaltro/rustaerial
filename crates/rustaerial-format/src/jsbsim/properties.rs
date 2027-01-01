//! The properties that a file defines itself, and those that its other parts would give.

use rustaerial_model::aircraft::Properties;

use super::read::{contents, text};
use crate::document::Element;
use crate::report::Report;

/// The parts that are not simulated yet but give properties that functions use, and the
/// change that brings them.
const CONTROLS: [&str; 3] = ["system", "autopilot", "flight_control"];
const CONTROLS_CHANGE: &str = "add-flight-control";

/// Defines all properties of the file, and notes the names that would come from parts that
/// are not simulated.
pub(super) fn read(root: Element<'_>, properties: &mut Properties, report: &mut Report) {
    for section in root.children() {
        // Its own parts come first.
        let mut own = contents(section);
        let others = own.split_off(section.children().count());
        // A file can serve several aircraft, which then set some of its properties
        // themselves. So those of the aircraft win.
        let has_file = section.block().is_some();
        for part in &others {
            if part.name() == "property" {
                define(*part, false, properties, report);
            }
        }
        for part in &own {
            if part.name() == "property" {
                define(*part, has_file, properties, report);
            }
        }
        if CONTROLS.contains(&section.name()) {
            for part in own.into_iter().chain(others) {
                promise(part, properties);
            }
        }
    }
}

/// Defines the properties among these elements.
pub(super) fn read_parts(parts: &[Element<'_>], properties: &mut Properties, report: &mut Report) {
    for part in parts.iter().filter(|part| part.name() == "property") {
        define(*part, false, properties, report);
    }
}

/// A property with what it is at the start: `<property value="1">name</property>`.
fn define(element: Element<'_>, wins: bool, properties: &mut Properties, report: &mut Report) {
    let Some((name, start)) = name_and_start(element, report) else { return };
    let is_new = properties.define(&name, start);
    if wins {
        properties.set_start(&name, start);
    } else if !is_new && element.value("value").is_some() {
        let text = format!("'{name}' exists already, so this value has no effect");
        report.warn_at(element, "value", text);
    }
}

/// Defines and sets the properties of an aircraft in our own format. They can also give a start
/// to what has a name already, or with `fixed="true"` be numbers that never change.
pub(super) fn read_starts(aircraft: Element<'_>, properties: &mut Properties, report: &mut Report) {
    for element in aircraft.children_named("property") {
        let Some((name, start)) = name_and_start(element, report) else { continue };
        match element.value("fixed") {
            None | Some("false") => {
                if !properties.start_with(&name, start) {
                    let text = format!("'{name}' is computed, so it cannot start with a value");
                    report.error(element, text);
                }
            }
            Some("true") => properties.name_constant(&name, "", start),
            Some(_) => report.error_at(element, "fixed", "'fixed' must be 'true' or 'false'"),
        }
    }
}

/// What a property is called, and its value. `None` if it has no name, which is reported.
fn name_and_start(element: Element<'_>, report: &mut Report) -> Option<(String, f64)> {
    let name = text(element);
    if name.is_empty() {
        report.error(element, "the name of the property is missing in it");
        return None;
    }
    let mut start = 0.0;
    if let Some(value) = element.value("value") {
        match value.trim().parse::<f64>() {
            Ok(value) if value.is_finite() => start = value,
            _ => {
                let text = format!("'{value}' is not a finite number");
                report.error_at(element, "value", text);
            }
        }
    }
    Some((name, start))
}

/// Notes the names that a channel or component of a control system gives.
fn promise(part: Element<'_>, properties: &mut Properties) {
    let mut waiting = vec![part];
    while let Some(element) = waiting.pop() {
        if element.name() == "output" {
            properties.promise(&text(element), CONTROLS_CHANGE);
        } else if let Some(name) = element.value("name") {
            let name = name.trim();
            if name.contains('/') {
                properties.promise(name, CONTROLS_CHANGE);
            } else {
                // Without a folder, it is in that of the controls and in small letters.
                let name = name.to_lowercase().replace(char::is_whitespace, "-");
                properties.promise(&format!("fcs/{name}"), CONTROLS_CHANGE);
            }
        }
        waiting.extend(element.children());
    }
}
