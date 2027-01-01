use rustaerial::Model;
use rustaerial::model::Quantity;
use rustaerial::model::air::AtmosphereSpec;

use crate::values::When::{Always, Never};
use crate::values::fields::{Field, Labels, Place, field};
use crate::values::states::Check;
use crate::values::{List, Shape, ValueKind};

const XY: Labels = &["x", "y"];

pub(super) fn fields(atmosphere: &mut Option<AtmosphereSpec>) -> Vec<Field<'_>> {
    let kind = if atmosphere.is_some() { "standard" } else { "none" };
    let mut fields = vec![field(
        "atmosphere",
        "",
        Never,
        Place::Fixed(kind.into()),
        "What the density for rotors and drag areas follows: standard for the US Standard \
         Atmosphere 1976, or none if it is `air/density` everywhere",
    )];
    // Each copy has a weather of its own, which starts with that of the description.
    if let Some(AtmosphereSpec { weather: _, pressure_gradient }) = atmosphere {
        fields.push(field(
            "pressure_gradient",
            "Pa/m",
            Always,
            Place::List(pressure_gradient, XY),
            "How much the pressure at sea level grows along x and y of the world",
        ));
    }
    fields
}

/// What each copy can change of it.
pub(super) fn list(list: &mut List<'_>, model: &Model<f64>) {
    let Some(first) = model.air().atmosphere.weather_place() else { return };
    let numbers = [
        (
            "air/temperature_offset",
            "K",
            Check::Finite,
            "How much warmer the air of this copy is than the standard at every altitude, from -90 \
             to 90",
        ),
        (
            "air/graded_offset",
            "K",
            Check::Finite,
            "How much warmer it is at sea level in addition, from -90 to 90. This fades in a line \
             to nothing at an altitude of 91 km",
        ),
        (
            "air/sea_level_pressure",
            "Pa",
            Check::AboveZero,
            "Pressure of the air of this copy at sea level, from 100 to 1000000",
        ),
        (
            "air/vapor",
            "1",
            Check::NotNegative,
            "Mass of vapour for each mass of dry air, up to 0.035, where the air can hold it",
        ),
    ];
    for (number, (path, unit, check, description)) in numbers.into_iter().enumerate() {
        let place = (Quantity::Air, first + number);
        list.state(path.into(), ValueKind::Input, unit, place, Shape(&[], check, 1), description);
    }
}
