//! Reads controllers for vehicles that rotors carry.

use rustaerial_math::Vec3;
use rustaerial_model::{ControlLevel, ControllerSettings, ControllerSpec};

use super::read::Reader;
use crate::document::Element;

impl<'a> Reader<'_, 'a, '_> {
    pub(super) fn controller(&mut self, element: Element<'a>) {
        let errors = self.context.report.errors();
        let Some(item) = self.item(element) else { return };
        let level = element.value("level").unwrap_or_default();
        let level = ControlLevel::ALL.iter().find(|(_, name)| *name == level);
        let usual = ControllerSettings::default();
        let vector = |name: &str, usual| match item.numbers(name).as_deref() {
            Some([x, y, z]) => Vec3::new(*x, *y, *z),
            _ => usual,
        };
        let settings = ControllerSettings {
            rate: item.number("rate").unwrap_or(usual.rate),
            rate_gain: item.number("rate_gain"),
            yaw_gain: item.number("yaw_gain"),
            attitude_gain: item.number("attitude_gain"),
            velocity_gain: item.number("velocity_gain"),
            position_gain: item.number("position_gain"),
            most_rate: vector("most_rate", usual.most_rate),
            most_tilt: item.number("most_tilt").unwrap_or(usual.most_tilt),
            most_speed: vector("most_speed", usual.most_speed),
        };
        for (body, affixes) in self.targets(element, &item, "body") {
            if !self.context.count(element) {
                return;
            }
            let name = self.name("controller", element, &affixes);
            let Some(&body) = self.handles.get(body) else { continue };
            let origin = self.origin(element, errors, &item);
            self.context.origins.controllers.push(origin);
            let level = level.map_or(ControlLevel::default(), |(level, _)| *level);
            self.context.builder.add_controller(ControllerSpec { name, body, level, settings });
        }
    }
}
