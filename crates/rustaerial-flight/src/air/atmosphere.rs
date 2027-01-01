//! Temperature, pressure and density of a copy, which can have weather.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::StageInput;
use rustaerial_model::air::{SeaLevel, Weather, WeatherValue};

use crate::Air;
use crate::weather::{self, Vapor, weather_atmosphere};

/// The weather at a position in the world. `None` on a standard day, whose air is cheaper.
fn weather<T: Real>(input: &StageInput<'_, T>, position: Vec3<T>) -> Option<Weather<T>> {
    let atmosphere = &input.model.air().atmosphere;
    let mut weather = atmosphere.weather(&input.state.air)?;
    let [along_x, along_y] = atmosphere.pressure_gradient;
    weather.sea_level_pressure += along_x * position.x + along_y * position.y;
    (weather != Weather::default()).then_some(weather)
}

/// The air at a position in the world in a copy.
#[inline]
pub(crate) fn air<T: Real>(input: &StageInput<'_, T>, position: Vec3<T>) -> Air<T> {
    let altitude = input.model.air().atmosphere.altitude + position.z;
    let mut air = match weather(input, position) {
        Some(weather) => weather_atmosphere(altitude, weather),
        None => crate::standard_atmosphere(altitude),
    };
    air.density *= input.state.variation.density;
    air
}

pub(super) fn value<T: Real>(input: &StageInput<'_, T>, body: usize, value: WeatherValue) -> T {
    use WeatherValue as V;
    let position = input.bodies[body].pose.point_to_parent(input.state.masses[body].center);
    let weather = weather(input, position);
    let given = weather.unwrap_or_default();
    let limited = given.limited();
    let here = || air(input, position);
    let standard = SeaLevel::STANDARD;
    let sea = || match weather {
        Some(weather) => weather::sea_level(weather),
        None => SeaLevel {
            temperature: T::from_f64(standard.temperature),
            pressure: T::from_f64(standard.pressure),
            density: T::from_f64(standard.density),
            speed_of_sound: T::from_f64(standard.speed_of_sound),
        },
    };
    // On a standard day a product gives the same as before there was weather, to the last bit.
    let share = |value: T, of: fn(SeaLevel<T>) -> T, standard: f64| match weather {
        Some(_) => value / of(sea()),
        None => value * T::from_f64(standard.recip()),
    };
    let vapor = || {
        let altitude = input.model.air().atmosphere.altitude + position.z;
        let Air { temperature, pressure, .. } = here();
        Vapor::new(limited.vapor, temperature, pressure, altitude)
    };
    match value {
        V::TemperatureOffset => given.temperature_offset,
        V::GradedOffset => given.graded_offset,
        V::SeaLevelPressure => given.sea_level_pressure,
        V::SeaLevelTemperature => sea().temperature,
        V::SeaLevelDensity => sea().density,
        V::SeaLevelSound => sea().speed_of_sound,
        V::TemperatureRatio => {
            share(here().temperature, |sea| sea.temperature, standard.temperature)
        }
        V::PressureRatio => share(here().pressure, |sea| sea.pressure, standard.pressure),
        V::DensityRatio => share(here().density, |sea| sea.density, standard.density),
        V::SoundRatio => {
            share(here().speed_of_sound, |sea| sea.speed_of_sound, standard.speed_of_sound)
        }
        V::DensityAltitude => weather::altitude_of_density(here().density),
        V::PressureAltitude => weather::altitude_of_pressure(here().pressure),
        V::Vapor => given.vapor,
        V::Humidity => vapor().humidity(),
        V::DewPoint => vapor().dew_point(),
        V::VaporPressure => vapor().pressure,
        V::SaturationPressure => vapor().saturation,
    }
}
