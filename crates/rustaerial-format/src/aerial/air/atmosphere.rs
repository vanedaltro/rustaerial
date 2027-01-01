use rustaerial_flight::vapor_of_humidity;
use rustaerial_model::air::{AtmosphereSpec, Weather};

use crate::aerial::read::{Item, Reader};
use crate::aerial::table::{Entry, Field, Sign, Value};
use crate::aerial::units::Quantity;
use crate::document::Element;

pub(in crate::aerial) static ATMOSPHERE: Entry = Entry {
    name: "atmosphere",
    about: "Lets the density of the air follow the altitude, by the US Standard Atmosphere 1976, \
            for rotors, drag areas and, where the MuJoCo option has a density or viscosity above \
            zero, MuJoCo's fluid forces. Without it they have one density everywhere. Aircraft and \
            barometers always have this atmosphere. 'altitude' of <place> says how high the ground \
            is. Its attributes make a day that differs from the standard, for all of them",
    is_single: true,
    fields: &[
        Field::number(
            "temperature_offset",
            Quantity::Temperature,
            Sign::Any,
            "How much warmer the air is than the standard at every altitude, from -90 to 90 K; 0 \
             if left out",
        )
        .own(),
        Field::number(
            "graded_offset",
            Quantity::Temperature,
            Sign::Any,
            "How much warmer it is at sea level in addition, from -90 to 90 K. This fades in a \
             line to nothing at an altitude of 91 km, so it changes the gradient; 0 if left out",
        )
        .own(),
        Field::number(
            "sea_level_pressure",
            Quantity::Pressure,
            Sign::Positive,
            "The pressure at sea level; 1013.25 hPa if left out",
        )
        .own(),
        Field::new(
            "pressure_gradient",
            Value::Numbers(Quantity::PressureGradient, 2, Sign::Any),
            "How much the pressure at sea level grows along x and y of the world; 0 0 if left out. \
             It makes no wind",
        )
        .own(),
        Field::number(
            "humidity",
            Quantity::Ratio,
            Sign::NotNegative,
            "The relative humidity at the origin of the world, from 0 to 1; 0 if left out. The \
             share of vapour is the same at every altitude where the air can hold it",
        )
        .own(),
    ],
    children: &[],
};

pub(super) fn read<'a>(
    reader: &mut Reader<'_, 'a, '_>,
    element: Element<'a>,
    item: &Item<'a>,
) -> AtmosphereSpec {
    let standard = Weather::default();
    let number = |name, usual| item.number(name).unwrap_or(usual);
    let dry = Weather {
        temperature_offset: number("temperature_offset", 0.0),
        graded_offset: number("graded_offset", 0.0),
        sea_level_pressure: number("sea_level_pressure", standard.sea_level_pressure),
        vapor: 0.0,
    };
    let humidity = number("humidity", 0.0);
    if humidity > 1.0 {
        let text = "'humidity' must be from 0 to 1: 60 % are 0.6";
        reader.context.report.error_at(element, "humidity", text);
    }
    let altitude = reader.context.builder.options.place.unwrap_or_default().altitude;
    let gradient = item.numbers("pressure_gradient").and_then(|numbers| numbers.try_into().ok());
    AtmosphereSpec {
        weather: Weather { vapor: vapor_of_humidity(humidity, altitude, dry), ..dry },
        pressure_gradient: gradient.unwrap_or_default(),
    }
}
