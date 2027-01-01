//! The named values of the air. Each part of it has a file here with its parameters, and with
//! the numbers of each copy that can be changed.

mod atmosphere;
mod downburst;
mod field;
mod gust;
mod turbulence;
mod wind;

use rustaerial::Model;
use rustaerial::flight::air_at;
use rustaerial::math::Vec3;
use rustaerial::model::air::{AirPart, AirSpec};
use rustaerial::model::{ModelBuilder, StageInput};

use super::fields::{Field, Owner};
use super::{List, Motions, Source, ValueKind, XYZ};
use crate::names::segment;

/// What the air is like where something of a model is.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum AirReading {
    /// Its velocity with all wind, in world axes.
    Wind,
    /// Its density for rotors and drag areas.
    Density,
}

/// The parameters of one part, always in the same order.
pub(super) fn fields(air: &mut AirSpec, part: AirPart) -> Vec<Field<'_>> {
    match part {
        AirPart::Wind => wind::fields(&mut air.profile),
        AirPart::Atmosphere => atmosphere::fields(&mut air.atmosphere),
        AirPart::Turbulence => air.turbulence.as_mut().map_or_default(turbulence::fields),
        AirPart::Gust(number) => air.gusts.get_mut(number).map_or_default(gust::fields),
        AirPart::Downburst(number) => {
            air.downbursts.get_mut(number).map_or_default(downburst::fields)
        }
        AirPart::Field(number) => air.fields.get_mut(number).map_or_default(field::fields),
    }
}

/// The paths of the gusts, downbursts and wind fields, with a `/` at the end.
fn paths(builder: &ModelBuilder) -> Vec<(AirPart, String)> {
    let AirSpec {
        profile: _,
        atmosphere: _,
        turbulence: _,
        gusts,
        downbursts,
        fields,
        // Only the stage that keeps them knows what they are.
        own: _,
    } = &builder.air;
    let mut paths = Vec::new();
    let mut add = |kind, part, name: &str, number| {
        paths.push((part, format!("{kind}/{}/", segment(name, number))));
    };
    for (number, gust) in gusts.iter().enumerate() {
        add("gust", AirPart::Gust(number), &gust.name, number);
    }
    for (number, downburst) in downbursts.iter().enumerate() {
        add("downburst", AirPart::Downburst(number), &downburst.name, number);
    }
    for (number, field) in fields.iter().enumerate() {
        add("wind_field", AirPart::Field(number), &field.name, number);
    }
    paths
}

impl List<'_> {
    /// The parameters of the air, what each copy can change of it, and the air where bodies and
    /// rotors are, unless it is the same everywhere.
    pub(super) fn air(&mut self, model: &Model<f64>, bodies: &[String]) {
        self.parameters(Owner::Air(AirPart::Wind), "air/");
        self.parameters(Owner::Air(AirPart::Atmosphere), "air/");
        atmosphere::list(self, model);
        self.parameters(Owner::Air(AirPart::Turbulence), "air/turbulence/");
        turbulence::list(self, model, bodies);
        for (part, path) in paths(self.builder) {
            self.parameters(Owner::Air(part), &path);
            if let AirPart::Gust(number) = part {
                gust::list(self, model, number, &path);
            }
        }
        let air = model.air();
        let moving = bodies.iter().enumerate().map(|(index, path)| (index + 1, path));
        let moving = moving.filter(|(body, _)| air.vehicle(*body).is_some());
        let places = moving.map(|(body, path)| (path.clone(), body, Vec3::ZERO));
        let rotors = self.paths.rotors.iter().zip(model.rotors());
        let rotors = rotors.map(|(path, rotor)| (path.clone(), rotor.body, rotor.position));
        for (path, body, point) in places.chain(rotors) {
            if !air.is_uniform() {
                let source = Source::Air { body, point, reading: AirReading::Wind };
                let description = "Velocity of the air there with all wind, in world axes";
                let wind = format!("{path}/wind");
                self.read_only(wind, ValueKind::Derived, "m/s", source, description);
                self.name_components(XYZ);
            }
            if air.atmosphere.is_followed {
                let source = Source::Air { body, point, reading: AirReading::Density };
                let description = "Density of the air there";
                let density = format!("{path}/air_density");
                self.read_only(density, ValueKind::Derived, "kg/m3", source, description);
            }
        }
    }
}

impl Motions {
    /// The air at a point of a body in the copy that it looks at.
    pub(super) fn air(
        &self,
        model: &Model<f64>,
        (body, point): (usize, Vec3<f64>),
        reading: AirReading,
        mut with: impl FnMut(f64),
    ) {
        let bodies = self.workspace.bodies();
        let Some(motion) = bodies.get(body) else { return };
        let state = &self.state;
        let input = StageInput { model, state, bodies, rotor_accelerations: &[] };
        let air = air_at(&input, body, motion.pose.point_to_parent(point));
        match reading {
            AirReading::Wind => air.velocity.to_array().into_iter().for_each(with),
            AirReading::Density => with(air.rotor_density),
        }
    }
}
