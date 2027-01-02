//! Days that differ from the standard: warmer or colder air, another pressure at sea level, and
//! humid air. `docs/notes/jsbsim-air.md` has the sources of the numbers.

use rustaerial_math::Real;
use rustaerial_model::air::{SeaLevel, Weather};

use crate::atmosphere::{
    Air, BOTTOM, EARTH_RADIUS, GAS_CONSTANT, HEAT_RATIO, LAYERS, PRESSURE_LAPSE, TOP, geopotential,
    weight_ratio,
};

/// The geopotential altitude in m where [`Weather::graded_offset`] is zero, as in JSBSim.
const FADED: f64 = 91_000.0;
/// The molecular weight of water through that of dry air.
const WATER: f64 = 18.016 / 28.9644;

/// The air at a geometric altitude in metres above sea level on a day with this weather, from -5
/// to 86 km as in [`standard_atmosphere`](crate::standard_atmosphere). Numbers of the weather outside of its limits count as
/// the nearest one inside.
///
/// The pressure is that of dry air at rest. Vapour makes the air lighter and sound faster where
/// it is, but not the pressure lower further up. The viscosity is that of dry air.
///
/// ```
/// use rustaerial_model::air::Weather;
///
/// let warm = Weather { temperature_offset: 20.0, ..Weather::default() };
/// let air = rustaerial_flight::weather_atmosphere(1_000.0_f64, warm);
/// let standard = rustaerial_flight::standard_atmosphere(1_000.0_f64);
/// assert!((air.temperature - standard.temperature - 20.0).abs() < 1e-9);
/// assert!(air.density < standard.density && air.pressure > standard.pressure);
/// ```
#[must_use]
pub fn weather_atmosphere<T: Real>(altitude: T, weather: Weather<T>) -> Air<T> {
    let n = T::from_f64;
    let weather = weather.limited();
    let altitude = altitude.select_less(n(BOTTOM), n(BOTTOM), altitude);
    let altitude = n(TOP).select_less(altitude, n(TOP), altitude);
    let height = geopotential(altitude);

    // From the sea up: how the pressure falls in each layer depends on its temperature.
    let mut pressure = weather.sea_level_pressure;
    let mut scaled = T::ZERO;
    for (number, layer) in LAYERS.iter().enumerate() {
        let next = LAYERS.get(number + 1).map(|next| n(next.base)).filter(|next| *next < height);
        let rise = next.unwrap_or(height) - n(layer.base);
        let base = n(layer.temperature) + offset(&weather, n(layer.base));
        let change = (n(layer.gradient) - weather.graded_offset / n(FADED)) * rise / base;
        scaled = base + base * change;
        pressure *= (n(-PRESSURE_LAPSE) * rise / base * mean_inverse(change)).exp();
        if next.is_none() {
            break;
        }
    }

    let temperature = scaled * weight_ratio(altitude);
    let vapor = Vapor::new(weather.vapor, temperature, pressure, altitude);
    let gas = n(GAS_CONSTANT) * vapor.lightness();
    Air {
        temperature,
        pressure,
        density: pressure / (gas * scaled),
        speed_of_sound: (n(HEAT_RATIO) * gas * scaled).sqrt(),
        viscosity: crate::atmosphere::viscosity(temperature),
    }
}

/// How much warmer it is than on a standard day at a geopotential altitude.
fn offset<T: Real>(weather: &Weather<T>, height: T) -> T {
    weather.temperature_offset + weather.graded_offset * (T::ONE - height / T::from_f64(FADED))
}

/// `ln(1 + x) / x`: the mean of `1 / T` in a layer whose temperature changes by the share `x`.
///
/// With it, layers with and without a gradient have the same formula, and one with a very small
/// gradient is exact too: the logarithm has the rounding of `1 + x`, and so has what it is
/// divided by.
fn mean_inverse<T: Real>(change: T) -> T {
    let end = T::ONE + change;
    if end == T::ONE { T::ONE } else { end.ln() / (end - T::ONE) }
}

/// Dry air at sea level on a day with this weather.
pub(crate) fn sea_level<T: Real>(weather: Weather<T>) -> SeaLevel<T> {
    let Air { temperature, pressure, density, speed_of_sound, .. } =
        weather_atmosphere(T::ZERO, Weather { vapor: T::ZERO, ..weather });
    SeaLevel { temperature, pressure, density, speed_of_sound }
}

/// The geometric altitude in m at which the standard atmosphere has this pressure in Pa.
pub(crate) fn altitude_of_pressure<T: Real>(pressure: T) -> T {
    // Equation 33 of the standard, solved for the height.
    altitude_of(pressure, |layer| (layer.pressure, layer.gradient / PRESSURE_LAPSE))
}

/// The geometric altitude in m at which the standard atmosphere has this density in kg/m^3. Both
/// go on with the last layer above 86 km.
pub(crate) fn altitude_of_density<T: Real>(density: T) -> T {
    // The density also falls with the temperature, so it has another power of it.
    altitude_of(density, |layer| {
        let density = layer.pressure / (GAS_CONSTANT * layer.temperature);
        (density, layer.gradient / (PRESSURE_LAPSE + layer.gradient))
    })
}

/// Where the standard has a value that falls with the height. `of` gives for a layer the value at
/// its base, and the power of it that the temperature follows: with the share `v` of the value at
/// the base, the temperature is `v^-power` of that at the base.
fn altitude_of<T: Real>(value: T, of: fn(&crate::atmosphere::Layer) -> (f64, f64)) -> T {
    let n = T::from_f64;
    let is_below = |layer: &&crate::atmosphere::Layer| value <= n(of(layer).0);
    let layer = LAYERS.iter().rev().find(is_below).unwrap_or(&LAYERS[0]);
    let (at_base, power) = of(layer);
    let logarithm = (value / n(at_base)).ln();
    let rise = if layer.gradient == 0.0 {
        // Pressure and density fall in the same way here.
        -logarithm * n(layer.temperature / PRESSURE_LAPSE)
    } else {
        ((n(-power) * logarithm).exp() - T::ONE) * n(layer.temperature / layer.gradient)
    };
    let (height, radius) = (n(layer.base) + rise, n(EARTH_RADIUS));
    height * (radius / (radius - height))
}

/// Water in the air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Vapor<T> {
    /// Its mass for each mass of dry air.
    pub ratio: T,
    /// Its pressure in Pa.
    pub pressure: T,
    /// The largest pressure that it can have at this temperature, in Pa.
    pub saturation: T,
}

/// The Magnus formula with the numbers of D. Sonntag, *Important new values of the physical
/// constants of 1986, vapour pressure formulations based on the ITS-90, and psychrometer
/// formulae*, Zeitschrift für Meteorologie 70, 1990: Pa, one, and degrees Celsius.
const MAGNUS: [f64; 3] = [611.2, 17.62, 243.12];
const CELSIUS: f64 = 273.15;

/// The most vapour that was measured at each geopotential altitude in m, by the document of the
/// standard atmosphere.
const MOST_VAPOR: [(f64, f64); 10] = [
    (0.0, 35_000e-6),
    (1_000.0, 31_000e-6),
    (2_000.0, 28_000e-6),
    (4_000.0, 22_000e-6),
    (6_000.0, 8_900e-6),
    (8_000.0, 4_700e-6),
    (10_000.0, 1_300e-6),
    (12_000.0, 230e-6),
    (14_000.0, 48e-6),
    (16_000.0, 38e-6),
];

impl<T: Real> Vapor<T> {
    /// What of this mixing ratio the air can have at a temperature, pressure and geometric
    /// altitude.
    pub fn new(ratio: T, temperature: T, pressure: T, altitude: T) -> Self {
        let n = T::from_f64;
        let [scale, slope, shift] = MAGNUS.map(n);
        let celsius = temperature - n(CELSIUS);
        let saturation = scale * (slope * celsius / (shift + celsius)).exp();
        // At a low pressure water boils, and nothing limits its share.
        let most = most_vapor(geopotential(altitude));
        let most = if saturation < pressure {
            let full = n(WATER) * saturation / (pressure - saturation);
            full.select_less(most, full, most)
        } else {
            most
        };
        let ratio = most.select_less(ratio, most, ratio);
        Self { ratio, pressure: pressure * ratio / (ratio + n(WATER)), saturation }
    }

    /// The gas constant of the air as a share of that of dry air.
    fn lightness(&self) -> T {
        (T::ONE + self.ratio / T::from_f64(WATER)) / (T::ONE + self.ratio)
    }

    /// From 0 to 1.
    pub fn humidity(&self) -> T {
        self.pressure / self.saturation
    }

    /// In K. Without vapour there is none, and it is the lowest that the formula has.
    pub fn dew_point(&self) -> T {
        let [scale, slope, shift] = MAGNUS.map(T::from_f64);
        let lowest = T::from_f64(CELSIUS) - shift;
        if self.pressure <= T::ZERO {
            return lowest;
        }
        let logarithm = (self.pressure / scale).ln();
        // The same as shift * logarithm / (slope - logarithm) above the lowest, without the
        // difference of two large numbers.
        lowest + shift * slope / (slope - logarithm)
    }
}

/// [`MOST_VAPOR`], linear between its values.
fn most_vapor<T: Real>(height: T) -> T {
    let n = T::from_f64;
    let (_, mut most) = MOST_VAPOR[0];
    for pair in MOST_VAPOR.windows(2) {
        let ((low, from), (high, to)) = (pair[0], pair[1]);
        if height <= n(low) {
            return n(most);
        }
        if height < n(high) {
            return n(from) + n((to - from) / (high - low)) * (height - n(low));
        }
        most = to;
    }
    n(most)
}

/// The mixing ratio of air with this relative humidity, from 0 to 1, at a geometric altitude in m
/// on a day with the temperature and pressure of `weather`: the
/// [`vapor`](Weather::vapor) of a weather that is so humid there.
///
/// The largest measured humidity of that altitude limits it.
///
/// ```
/// use rustaerial_model::air::Weather;
///
/// let vapor = rustaerial_flight::vapor_of_humidity(0.5, 0.0, Weather::default());
/// assert!((vapor - 0.0053).abs() < 1e-4);
/// ```
#[must_use]
pub fn vapor_of_humidity(humidity: f64, altitude: f64, weather: Weather<f64>) -> f64 {
    let Air { temperature, pressure, .. } = weather_atmosphere(altitude, weather);
    let full = Vapor::new(0.0, temperature, pressure, altitude);
    let wanted = humidity.clamp(0.0, 1.0) * full.saturation;
    let ratio = if wanted < pressure { WATER * wanted / (pressure - wanted) } else { 1.0 };
    Vapor::new(ratio, temperature, pressure, altitude).ratio
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::standard_atmosphere;

    const WARM: Weather<f64> = Weather {
        temperature_offset: -12.0,
        graded_offset: 30.0,
        sea_level_pressure: 103_800.0,
        vapor: 0.02,
    };

    /// All numbers of two kinds of air, as ratios.
    fn ratios(ours: Air<f64>, other: Air<f64>) -> [f64; 5] {
        [
            ours.temperature / other.temperature,
            ours.pressure / other.pressure,
            ours.density / other.density,
            ours.speed_of_sound / other.speed_of_sound,
            ours.viscosity / other.viscosity,
        ]
    }

    /// JSBSim's dry air has the molecular weight 28.9645 and ours that of the standard, 28.9644. So
    /// its pressure is ours with an exponent that is larger by this ratio, and the difference grows
    /// with the altitude and the cold. With the ratio taken into account, nothing is left of it.
    /// The specification asks for 1e-4 at 1,000 m without that.
    #[test]
    fn other_days_match_jsbsim() {
        let text = include_str!("../tests/data/weather-jsbsim.csv");
        let heavier: f64 = 28.9645 / 28.9644;
        let (mut count, mut most) = (0, 0.0_f64);
        for line in text.lines().filter(|line| !line.starts_with('#')) {
            let row: Vec<f64> = line.split(',').map(|number| number.parse().unwrap()).collect();
            let &[
                temperature_offset,
                graded_offset,
                sea_level_pressure,
                vapor,
                altitude,
                temperature,
                pressure,
                density,
                sound,
                density_altitude,
                pressure_altitude,
                vapor_pressure,
                humidity,
                dew_point,
            ] = row.as_slice()
            else {
                panic!("a row has the wrong length")
            };
            let weather = Weather { temperature_offset, graded_offset, sea_level_pressure, vapor };
            let air = weather_atmosphere(altitude, weather);
            let water = Vapor::new(vapor, air.temperature, air.pressure, altitude);
            let same = |name: &str, ours: f64, theirs: f64, limit: f64| {
                let error = (ours - theirs).abs();
                assert!(error <= limit, "{name} {error:e}: {ours} instead of {theirs} in {line}");
            };
            same("temperature", air.temperature, temperature, 1e-6);
            // How much vapour full air holds also depends on the pressure, by up to 1e-7 here.
            let change = (air.pressure / sea_level_pressure).powf(heavier - 1.0);
            same("pressure", air.pressure * change, pressure, 1e-8 * pressure);
            same("density", air.density * change * heavier, density, 2e-7 * density);
            let apart = (air.density / density - 1.0).abs();
            // What the guides say.
            let limit = match temperature_offset + graded_offset {
                _ if altitude == 1000.0 => 1e-5,
                offset if offset < -60.0 => 7e-5,
                _ => 5e-5,
            };
            assert!(apart < limit, "{apart} in {line}");
            most = most.max(apart);
            same("sound", air.speed_of_sound, sound, 2.5e-6 * sound);
            // 7e-5 of the pressure are 0.6 m, where it falls to 1/e in less than 8,500 m. JSBSim
            // has one more layer above 86 km, where our standard ends.
            for (name, ours, theirs) in [
                ("density altitude", altitude_of_density(air.density), density_altitude),
                ("pressure altitude", altitude_of_pressure(air.pressure), pressure_altitude),
            ] {
                if theirs < TOP {
                    same(name, ours, theirs, 0.6);
                }
            }
            same("vapour", water.pressure, vapor_pressure, 5e-5 * vapor_pressure);
            same("humidity", water.humidity(), humidity, 5e-5 * humidity);
            same("dew point", water.dew_point(), dew_point, 1e-3);
            count += 1;
        }
        assert_eq!(count, 11 * 14);
        assert!(most > 6e-5, "the coldest day shows the difference: {most}");
    }

    #[test]
    fn a_day_without_a_difference_is_the_standard_day() {
        for step in -60..=900 {
            let altitude = f64::from(step) * 100.0;
            let ours = weather_atmosphere(altitude, Weather::default());
            for ratio in ratios(ours, standard_atmosphere(altitude)) {
                assert!((ratio - 1.0).abs() < 1e-13, "{altitude} m: {ratio}");
            }
        }
    }

    /// The pressure against the sum of the weight of the air, without the formula for a layer.
    #[test]
    fn the_pressure_carries_the_air_above() {
        let weather = Weather { vapor: 0.0, ..WARM };
        for end in [-3_000.0, 7_000.0, 30_000.0, 84_000.0] {
            // Simpson's rule. Its step is small, since it does not know where the layers meet.
            let count = 200_000;
            let step = geopotential(end) / f64::from(count);
            let slope = |number: f64| {
                let height = number * step;
                let altitude = EARTH_RADIUS * height / (EARTH_RADIUS - height);
                let air = weather_atmosphere(altitude, weather);
                PRESSURE_LAPSE * weight_ratio(altitude) / air.temperature
            };
            let sum: f64 = (0..count)
                .map(f64::from)
                .map(|at| slope(at) + 4.0 * slope(at + 0.5) + slope(at + 1.0))
                .sum();
            let expected = weather.sea_level_pressure * (-sum * step / 6.0).exp();
            let found = weather_atmosphere(end, weather).pressure;
            assert!((found / expected - 1.0).abs() < 1e-9, "{end}: {found} {expected}");
        }
    }

    /// The same limit as for the standard atmosphere, and twice the rounding of the exponent: here
    /// each layer below has its own.
    #[test]
    fn other_days_in_32_bit() {
        for graded_offset in [30.0, 1e-3, -1e-6] {
            let single = Weather {
                temperature_offset: -12.0_f32,
                graded_offset,
                sea_level_pressure: 103_800.0,
                vapor: 0.02,
            };
            let double = Weather { graded_offset: f64::from(graded_offset), ..WARM };
            for step in -50_i16..=860 {
                let altitude = f32::from(step) * 100.0;
                let Air { temperature, pressure, density, speed_of_sound, viscosity } =
                    weather_atmosphere(altitude, single);
                let single = Air {
                    temperature: f64::from(temperature),
                    pressure: f64::from(pressure),
                    density: f64::from(density),
                    speed_of_sound: f64::from(speed_of_sound),
                    viscosity: f64::from(viscosity),
                };
                for ratio in ratios(single, weather_atmosphere(f64::from(altitude), double)) {
                    let limit = 68.0 * f64::from(f32::EPSILON) + 6e-7;
                    assert!((ratio - 1.0).abs() < limit, "{altitude} m: {ratio}");
                }
            }
        }
    }

    /// Any number can be written into a copy.
    #[test]
    fn impossible_weather_counts_as_the_nearest_possible_one() {
        let huge = [f64::MAX, f64::INFINITY, -f64::MAX, f64::NEG_INFINITY, 0.0];
        for (place, number) in (0..4).flat_map(|place| huge.map(|number| (place, number))) {
            let mut weather = WARM;
            *[
                &mut weather.temperature_offset,
                &mut weather.graded_offset,
                &mut weather.sea_level_pressure,
                &mut weather.vapor,
            ][place] = number;
            for altitude in [-9e9, 0.0, 11_000.0, 20_000.0, 71_000.0, 9e9] {
                let Air { temperature, pressure, density, speed_of_sound, viscosity } =
                    weather_atmosphere(altitude, weather);
                for value in [temperature, pressure, density, speed_of_sound, viscosity] {
                    assert!(value.is_finite() && value > 0.0, "{weather:?} at {altitude} m");
                }
            }
        }
        let coldest = Weather { temperature_offset: -90.0, graded_offset: -90.0, ..WARM };
        for step in 0..=86 {
            // The Magnus formula ends at 30 K.
            assert!(weather_atmosphere(f64::from(step) * 1e3, coldest).temperature > 45.0);
        }
    }

    #[test]
    fn altitudes_are_found_again() {
        for step in -50..=795 {
            let altitude = f64::from(step) * 100.0;
            let air = standard_atmosphere(altitude);
            assert!((altitude_of_pressure(air.pressure) - altitude).abs() < 1e-7, "{altitude}");
            assert!((altitude_of_density(air.density) - altitude).abs() < 1e-7, "{altitude}");
            let single = altitude_of_density(standard_atmosphere(f32::from_f64(altitude)).density);
            assert!((f64::from(single) - altitude).abs() < 1.0, "{altitude}: {single}");
        }
    }

    #[test]
    fn humidity_becomes_vapour_and_back() {
        for altitude in [0.0, 500.0, 2_500.0] {
            for humidity in [0.0, 0.3, 1.0] {
                let vapor = vapor_of_humidity(humidity, altitude, Weather { vapor: 0.0, ..WARM });
                let air = weather_atmosphere(altitude, Weather { vapor, ..WARM });
                let found = Vapor::new(vapor, air.temperature, air.pressure, altitude).humidity();
                assert!((found - humidity).abs() < 1e-12, "{altitude} {humidity}: {found}");
            }
        }
        // Nobody measured saturated air of 50 degrees Celsius.
        let hot = Weather { temperature_offset: 35.0, ..Weather::default() };
        assert!((vapor_of_humidity(1.0, 0.0, hot) - 0.035).abs() < 1e-15);
        // At saturation the dew point is the temperature.
        let air = weather_atmosphere(500.0, Weather { vapor: 0.1, ..Weather::default() });
        let full = Vapor::new(0.1, air.temperature, air.pressure, 500.0);
        assert!((full.dew_point() - air.temperature).abs() < 1e-9);
    }
}
