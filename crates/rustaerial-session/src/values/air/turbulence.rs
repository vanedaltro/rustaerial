use rustaerial::Model;
use rustaerial::model::Quantity;
use rustaerial::model::air::{TurbulenceMemory as Memory, TurbulenceSpec, TurbulenceValue as V};

use crate::values::fields::Field;
use crate::values::states::Check;
use crate::values::{List, Shape, THREE, ValueKind};

/// Every copy has its own numbers, which start with those of the description.
pub(super) fn fields(turbulence: &mut TurbulenceSpec) -> Vec<Field<'_>> {
    let TurbulenceSpec {
        kind: _,
        wind_speed: _,
        severity: _,
        span: _,
        gain: _,
        rate: _,
        rhythm: _,
    } = turbulence;
    Vec::new()
}

/// What each copy can change of it, and what it is now.
pub(super) fn list(list: &mut List<'_>, model: &Model<f64>, bodies: &[String]) {
    let Some(turbulence) = &model.air().turbulence else { return };
    let first = turbulence.settings_place();
    for (number, (name, unit, check, value)) in [
        ("type", "1", Check::Finite, V::Kind),
        ("wind_speed", "m/s", Check::NotNegative, V::WindSpeed),
        ("severity", "1", Check::NotNegative, V::Severity),
        ("gain", "1", Check::Share, V::Gain),
        ("rate", "Hz", Check::NotNegative, V::Rate),
        ("rhythm", "1", Check::Share, V::Rhythm),
    ]
    .into_iter()
    .enumerate()
    {
        let (path, place) = (format!("air/turbulence/{name}"), (Quantity::Air, first + number));
        let shape = Shape(&[], check, 1);
        list.state(path, ValueKind::Input, unit, place, shape, value.description());
    }
    for (vehicle, body) in model.air().vehicles.iter().enumerate() {
        let first = turbulence.vehicle(vehicle).start;
        let path = &bodies[body - 1];
        list.state(
            format!("{path}/turbulence/span"),
            ValueKind::Input,
            "m",
            (Quantity::Air, first + Memory::SPAN),
            Shape(&[], Check::NotNegative, 1),
            "Wing span, which says how turbulence turns the air; 0 if it does not",
        );
        list.state(
            format!("{path}/turbulence/velocity"),
            ValueKind::State,
            "m/s",
            (Quantity::Air, first + Memory::VELOCITY),
            THREE,
            "Velocity of the turbulence at the centre of mass, in world axes. Each step gives it \
             anew",
        );
        list.state(
            format!("{path}/turbulence/turning"),
            ValueKind::State,
            "rad/s",
            (Quantity::Air, first + Memory::TURNING),
            THREE,
            "How fast turbulence turns the air around it, in world axes. Each step gives it anew",
        );
    }
}
