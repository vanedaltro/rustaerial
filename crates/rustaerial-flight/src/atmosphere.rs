//! *U.S. Standard Atmosphere, 1976*, NOAA, NASA and US Air Force
//! (NOAA-S/T 76-1562, NASA-TM-X-74335). Equation and table numbers are from
//! there.

use rustaerial_math::Real;

/// The air at one place.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Air<T> {
    /// Temperature in K.
    pub temperature: T,
    /// Pressure in Pa.
    pub pressure: T,
    /// Density in kg/m^3.
    pub density: T,
    /// Speed of sound in m/s.
    pub speed_of_sound: T,
    /// Dynamic viscosity in Pa s.
    pub viscosity: T,
}

/// The radius of the Earth in m that turns geometric into geopotential altitude.
pub(crate) const EARTH_RADIUS: f64 = 6_356_766.0;
/// The gas constant of air at sea level, `R*/M0`, in J/(kg K).
pub(crate) const GAS_CONSTANT: f64 = 8314.32 / 28.9644;
/// `g0' M0/R*` in K/m: how fast pressure falls with height.
pub(crate) const PRESSURE_LAPSE: f64 = 9.80665 / GAS_CONSTANT;
/// The ratio of the specific heats.
pub(crate) const HEAT_RATIO: f64 = 1.4;
/// `beta` of equation 51, in kg/(s m K^(1/2)).
const VISCOSITY_FACTOR: f64 = 1.458e-6;
/// Sutherland's constant in K. Equation 51 and the tables use this value, not
/// the rounded 110 K in the list of constants.
const SUTHERLAND: f64 = 110.4;

/// The lowest altitude of the tables in m.
pub(crate) const BOTTOM: f64 = -5_000.0;
/// The altitude in m above which air is no longer well mixed.
pub(crate) const TOP: f64 = 86_000.0;

/// A range of heights in which the temperature is linear (table 4).
pub(crate) struct Layer {
    /// Geopotential altitude of its lower edge in m.
    pub base: f64,
    /// Molecular-scale temperature there in K.
    pub temperature: f64,
    /// Change of the temperature in K/m.
    pub gradient: f64,
    /// Pressure there in Pa: equation 33 at the top of the layer below. A test
    /// checks that the layers join.
    pub pressure: f64,
}

const fn layer(base: f64, temperature: f64, gradient: f64, pressure: f64) -> Layer {
    Layer { base, temperature, gradient, pressure }
}

pub(crate) const LAYERS: [Layer; 7] = [
    layer(0.0, 288.15, -0.0065, 101325.0),
    layer(11_000.0, 216.65, 0.0, 22632.06397346291),
    layer(20_000.0, 216.65, 0.001, 5474.8886696777745),
    layer(32_000.0, 228.65, 0.0028, 868.0186847552279),
    layer(47_000.0, 270.65, 0.0, 110.90630555496608),
    layer(51_000.0, 270.65, -0.0028, 66.93887311868738),
    layer(71_000.0, 214.65, -0.002, 3.956420428040732),
];

/// Where the molecular weight starts to change, in m.
const MIXED: f64 = 80_000.0;
/// The distance in m between the values of [`WEIGHT_RATIO`].
const WEIGHT_STEP: f64 = 500.0;
/// The molecular weight from 80 to 86 km, divided by that at sea level (table 8).
const WEIGHT_RATIO: [f64; 13] = [
    1.0, 0.999996, 0.999989, 0.999971, 0.999941, 0.999909, 0.999870, 0.999829, 0.999786, 0.999741,
    0.999694, 0.999641, 0.999579,
];

/// The US Standard Atmosphere 1976 at a geometric altitude in metres above sea
/// level, from -5 to 86 km.
///
/// Below and above this range the air is that of the nearest edge. Above 86 km
/// that is much too dense. An altitude that is not a number gives values that
/// are not numbers.
///
/// From 80 to 86 km the temperature includes the small change of the molecular
/// weight. The printed tables leave it out there, and ask the reader to correct
/// them (section 1.2.4). The difference is at most 0.04 percent.
///
/// ```
/// let air = rustaerial_flight::standard_atmosphere(1_500.0_f64);
/// assert!((air.density - 1.0581).abs() < 5e-5);
/// ```
#[must_use]
pub fn standard_atmosphere<T: Real>(altitude: T) -> Air<T> {
    let n = T::from_f64;
    let altitude = altitude.select_less(n(BOTTOM), n(BOTTOM), altitude);
    let altitude = n(TOP).select_less(altitude, n(TOP), altitude);

    let height = geopotential(altitude);

    let above = |layer: &&Layer| height >= n(layer.base);
    let layer = LAYERS.iter().rev().find(above).unwrap_or(&LAYERS[0]);
    let rise = height - n(layer.base);
    let base = n(layer.temperature);
    // The temperature if the molecular weight were that at sea level (equation 23).
    let scaled = base + n(layer.gradient) * rise;
    // Equation 33.
    let ratio = if layer.gradient == 0.0 {
        (n(-PRESSURE_LAPSE) * rise / base).exp()
    } else {
        (base / scaled).powf(n(PRESSURE_LAPSE / layer.gradient))
    };
    let pressure = n(layer.pressure) * ratio;

    let temperature = scaled * weight_ratio(altitude);
    Air {
        temperature,
        pressure,
        // Equations 42 and 50. Both hold the ratio of temperature to weight, so
        // they need the scaled temperature.
        density: pressure / (n(GAS_CONSTANT) * scaled),
        speed_of_sound: (n(HEAT_RATIO * GAS_CONSTANT) * scaled).sqrt(),
        viscosity: viscosity(temperature),
    }
}

/// Equation 18. Gravity becomes weaker with height; this altitude is the one that needs the same
/// energy at constant gravity.
pub(crate) fn geopotential<T: Real>(altitude: T) -> T {
    let radius = T::from_f64(EARTH_RADIUS);
    altitude * (radius / (radius + altitude))
}

/// Equation 51.
pub(crate) fn viscosity<T: Real>(temperature: T) -> T {
    T::from_f64(VISCOSITY_FACTOR) * temperature * temperature.sqrt()
        / (temperature + T::from_f64(SUTHERLAND))
}

/// Table 8, linear between its values.
pub(crate) fn weight_ratio<T: Real>(altitude: T) -> T {
    let n = T::from_f64;
    let mut start = MIXED;
    for pair in WEIGHT_RATIO.windows(2) {
        let end = start + WEIGHT_STEP;
        if altitude >= n(start) && altitude <= n(end) {
            let share = (altitude - n(start)) / n(WEIGHT_STEP);
            return n(pair[0]) + n(pair[1] - pair[0]) * share;
        }
        start = end;
    }
    T::ONE
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layers_join() {
        for pair in LAYERS.windows(2) {
            let (below, above) = (&pair[0], &pair[1]);
            let rise = above.base - below.base;
            let temperature = below.temperature + below.gradient * rise;
            assert!((temperature - above.temperature).abs() < 1e-10);
            // The hydrostatic equation integrated with Simpson's rule, not with
            // equation 33. Its error falls with the fourth power of the step and
            // is far below the limit; the rest is rounding of the sum.
            let steps: u32 = 1000;
            let step = rise / f64::from(steps);
            let slope = |at: f64| PRESSURE_LAPSE / (below.temperature + below.gradient * at);
            let sum: f64 = (0..steps)
                .map(|i| f64::from(i) * step)
                .map(|at| slope(at) + 4.0 * slope(at + step / 2.0) + slope(at + step))
                .sum();
            let pressure = below.pressure * (-sum * step / 6.0).exp();
            assert!((pressure / above.pressure - 1.0).abs() < 1e-12, "{}", above.base);
        }
    }
}
