//! The named values of aircraft, by their names in SI units and by those of JSBSim.

use rustaerial::Model;
use rustaerial::flight::AircraftForces;
use rustaerial::model::air::AirSlot;
use rustaerial::model::aircraft::{Listed, Signal, Source as From, View};
use rustaerial::model::{Quantity, StageInput};

use super::units::UNKNOWN;
use super::{Check, List, Motions, Shape, Slots, Source, ValueInfo, ValueKind, When};
use crate::names::segment;

/// A number of the state under a name with another unit or origin. The value is
/// `(number + offset) * factor`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Scale {
    pub factor: f64,
    pub offset: f64,
}

impl Scale {
    /// Whether the value is the number itself.
    pub fn is_none(self) -> bool {
        self == Self { factor: 1.0, offset: 0.0 }
    }

    pub fn value(self, number: f64) -> f64 {
        (number + self.offset) * self.factor
    }

    /// The number that gives a value.
    pub fn number(self, value: f64) -> f64 {
        value / self.factor - self.offset
    }
}

impl List<'_> {
    /// All values of an aircraft. The names of JSBSim stand alone if there is only one
    /// aircraft, so that they are the same as there.
    pub(super) fn aircraft(&mut self, model: &Model<f64>, number: usize) {
        let spec = &self.builder.aircraft()[number];
        let path = format!("aircraft/{}", segment(&spec.name, number));
        let is_alone = model.aircraft().len() == 1;
        for listed in spec.properties.names(&spec.ground.contacts) {
            let Listed { name, unit, description, view, is_writable, is_si } = listed;
            let path = match (is_si, is_alone) {
                (true, _) => format!("{path}/{name}"),
                (false, true) => name.into_owned(),
                (false, false) => format!("{path}/jsbsim/{name}"),
            };
            let place = place_of(model, number, &view);
            let info = ValueInfo {
                path,
                unit,
                description,
                kind: match view.source {
                    From::Stored(_) => ValueKind::Input,
                    From::Constant(_) => ValueKind::Parameter,
                    _ => ValueKind::Derived,
                },
                components: &[],
                change: if is_writable && place.is_some() { When::Always } else { When::Never },
                is_per_copy: true,
            };
            let source = match place {
                Some((slots, scale)) => Source::Scaled { slots, scale },
                None => Source::Aircraft { number, view },
            };
            self.entries.push(super::Entry { info, source });
        }
        let aircraft = &model.aircraft()[number];
        let (first, end) = (aircraft.numbers.start, aircraft.numbers.end);
        let after = aircraft.stored + aircraft.stored_count;
        let state = ValueKind::State;
        let description = "What it remembers of the last step, such as whether there was one and how \
                           fast its velocity changed";
        let shape = |count| Shape(&[], Check::Finite, count);
        let place = (Quantity::Properties, first);
        let count = aircraft.stored - first;
        self.state(format!("{path}/step_memory"), state, UNKNOWN, place, shape(count), description);
        if end > after {
            let description = "What its control system remembers of earlier steps, such as in filters \
                               and delays; its length depends on the settings";
            let place = (Quantity::Properties, after);
            let name = format!("{path}/control_memory");
            self.state(name, state, UNKNOWN, place, shape(end - after), description);
        }
    }
}

/// The number of the state that a view shows, if it is one.
fn place_of(model: &Model<f64>, number: usize, view: &View) -> Option<(Slots, Scale)> {
    let aircraft = model.aircraft().get(number)?;
    if view.takes_size {
        return None;
    }
    let position = |axis| {
        let body = model.bodies().get(aircraft.body)?;
        // The altitude is that of the centre of mass, which can be elsewhere in a body.
        let is_center = body.mass.center == rustaerial::math::Vec3::ZERO;
        // What hangs on another body has other positions.
        (is_center && aircraft.is_free)
            .then_some((Quantity::Positions, body.positions.start + axis))
    };
    let place = model.options().place.unwrap_or_default();
    let wind = model.options().wind;
    // The axes of the world, where they are north, west and up.
    let is_north = place.heading == 0.0;
    let ((quantity, first), sign, offset) = match view.source {
        From::Stored(place) => ((Quantity::Properties, aircraft.stored + place), 1.0, 0.0),
        From::Air(value) => {
            let AirSlot { place, factor, offset } = value.slot(model.air())?;
            ((Quantity::Air, place), factor, offset)
        }
        From::Signal(Signal::Altitude) => (position(2)?, 1.0, place.altitude),
        From::Signal(Signal::Height) => (position(2)?, 1.0, 0.0),
        From::Signal(Signal::WindNorth) if is_north => ((Quantity::Variation, 0), 1.0, wind.x),
        From::Signal(Signal::WindEast) if is_north => ((Quantity::Variation, 1), -1.0, wind.y),
        From::Signal(Signal::WindUp) => ((Quantity::Variation, 2), 1.0, wind.z),
        _ => return None,
    };
    let slots = Slots { quantity, first, count: 1, check: Check::Finite };
    Some((slots, Scale { factor: view.factor * sign, offset }))
}

impl Motions {
    /// A value of an aircraft in the copy that it looks at.
    pub(super) fn aircraft(&self, model: &Model<f64>, number: usize, view: &View) -> Option<f64> {
        let (state, workspace) = (&self.state, &self.workspace);
        let bodies = workspace.bodies();
        let rotor_accelerations = workspace.rotor_accelerations();
        let input = StageInput { model, state, bodies, rotor_accelerations };
        let forces = AircraftForces::new(model)?;
        forces.read(&input, number, view, workspace.aircraft(), workspace.accelerations())
    }
}
