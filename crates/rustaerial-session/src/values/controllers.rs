//! The values of controllers that a model has for vehicles with rotors.

use rustaerial::Model;
use rustaerial::model::{ControllerSettings, ControllerSpec, Quantity};

use super::fields::{Field, Owner, Place, field};
use super::{List, ONE, ValueKind, When};
use crate::names::segment;

impl List<'_> {
    /// Its switch, its four commands and its settings.
    pub(super) fn controller(&mut self, model: &Model<f64>, number: usize) {
        let controller = &model.controllers()[number];
        let path = format!("controller/{}", segment(model.controller_name(number), number));
        let first = controller.numbers.start;
        let place = |offset| (Quantity::Properties, first + offset);
        let description = "Whether it works: 0 switches it off, so that other control values stay";
        let input = ValueKind::Input;
        self.state(format!("{path}/execute"), input, "1", place(0), ONE, description);
        for (offset, (name, unit, description)) in (1..).zip(controller.level.commands()) {
            self.state(format!("{path}/{name}"), input, unit, place(offset), ONE, description);
        }
        self.parameters(Owner::Controller(number), &format!("{path}/"));
    }
}

/// The settings of a controller.
pub(super) fn fields(spec: &mut ControllerSpec) -> Vec<Field<'_>> {
    let ControllerSettings {
        rate,
        rate_gain,
        yaw_gain,
        attitude_gain,
        velocity_gain,
        position_gain,
        most_rate,
        most_tilt,
        most_speed,
    } = &mut spec.settings;
    let always = When::Always;
    let gain = |name, place, description| {
        field(name, "1/s", When::Always, Place::Limit(place), description)
    };
    vec![
        field("rate", "Hz", always, Place::Number(rate), "How often it works"),
        gain("rate_gain", rate_gain, "How much of an error of roll and pitch rate goes per second"),
        gain("yaw_gain", yaw_gain, "The same for the turn rate about z"),
        gain("attitude_gain", attitude_gain, "The same for the attitude"),
        gain("velocity_gain", velocity_gain, "The same for the velocity"),
        gain("position_gain", position_gain, "The same for the position"),
        field("most_rate", "rad/s", always, Place::Vector(most_rate), "The fastest turns"),
        field("most_tilt", "rad", always, Place::Number(most_tilt), "The largest tilt"),
        field("most_speed", "m/s", always, Place::Vector(most_speed), "The highest speeds"),
    ]
}
