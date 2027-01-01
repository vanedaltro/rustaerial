//! Whether and how the density, temperature and pressure follow the altitude, and how a day
//! differs from the standard.

use rustaerial_math::Real;

use super::{AirModel, AirSlot, AirValue, Plan};
use crate::Options;
use crate::aircraft::{FPS, FT, Name, ONE, PSF, RANKINE, SLUG_FT3, Unit, air_name};
use crate::builder::fits;

/// How a day differs from the US Standard Atmosphere 1976. The default is a day without any
/// difference.
///
/// Every altitude can have another temperature. The pressure is then that of air at rest: it
/// starts with the pressure at sea level, and falls more slowly in warm air.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Weather<T> {
    /// How much warmer the air is at every altitude, in K.
    pub temperature_offset: T,
    /// How much warmer it is at sea level in addition, in K. This fades out in a line with the
    /// altitude, and is zero at a geopotential altitude of 91 km, as in JSBSim. So it changes
    /// the gradient of the temperature.
    pub graded_offset: T,
    /// The pressure at sea level in Pa.
    pub sea_level_pressure: T,
    /// The mass of vapour for each mass of dry air. Where the air cannot hold so much, it has
    /// less.
    pub vapor: T,
}

impl<T: Real> Default for Weather<T> {
    fn default() -> Self {
        Self {
            temperature_offset: T::ZERO,
            graded_offset: T::ZERO,
            sea_level_pressure: T::from_f64(SeaLevel::STANDARD.pressure),
            vapor: T::ZERO,
        }
    }
}

impl<T: Real> Weather<T> {
    /// The largest [`temperature_offset`](Self::temperature_offset) and
    /// [`graded_offset`](Self::graded_offset) in K, up and down. No day on Earth comes near it,
    /// and with more the coldest layer would come near absolute zero.
    pub const MOST_OFFSET: f64 = 90.0;
    /// The smallest and the largest pressure at sea level in Pa. On Earth it is from 870 to
    /// 1,085 hPa.
    pub const PRESSURES: [f64; 2] = [100.0, 1e6];
    /// The largest mixing ratio. That is the most humid air which was measured at the sea.
    pub const MOST_VAPOR: f64 = 0.035;

    /// The nearest weather within these limits. Whoever changes a copy can write any number.
    #[must_use]
    pub fn limited(self) -> Self {
        let n = T::from_f64;
        let most = n(Self::MOST_OFFSET);
        let [low, high] = Self::PRESSURES.map(n);
        Self {
            temperature_offset: between(self.temperature_offset, -most, most),
            graded_offset: between(self.graded_offset, -most, most),
            sea_level_pressure: between(self.sea_level_pressure, low, high),
            vapor: between(self.vapor, T::ZERO, n(Self::MOST_VAPOR)),
        }
    }

    /// As the numbers of a copy, and back.
    fn to_array(self) -> [T; 4] {
        [self.temperature_offset, self.graded_offset, self.sea_level_pressure, self.vapor]
    }
}

fn between<T: Real>(value: T, low: T, high: T) -> T {
    let value = value.select_less(low, low, value);
    high.select_less(value, high, value)
}

/// What the air is like at sea level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SeaLevel<T> {
    /// In K.
    pub temperature: T,
    /// In Pa.
    pub pressure: T,
    /// In kg/m^3.
    pub density: T,
    /// In m/s.
    pub speed_of_sound: T,
}

impl SeaLevel<f64> {
    /// On a standard day, by the U.S. Standard Atmosphere 1976.
    pub const STANDARD: Self = Self {
        temperature: 288.15,
        pressure: 101_325.0,
        density: 101_325.0 * 28.9644 / (8314.32 * 288.15),
        // The square root of 1.4 times pressure through density.
        speed_of_sound: 340.294_1,
    };
}

/// The atmosphere of the forces on rotors, drag areas and MuJoCo's simple fluid, and the
/// weather. Without it they have the one density and viscosity of the [`Options`], while
/// aircraft and barometers have the standard atmosphere.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AtmosphereSpec {
    /// How every copy differs from a standard day at the start.
    pub weather: Weather<f64>,
    /// How much the pressure at sea level grows with each metre along x and y of the world, in
    /// Pa/m. On a weather map it is up to some hPa for 100 km. It makes no wind here.
    pub pressure_gradient: [f64; 2],
}

/// The atmosphere of a compiled model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Atmosphere<T> {
    /// The altitude of the origin of the world above sea level in m.
    pub altitude: T,
    /// Whether rotors, drag areas and the simple fluid follow it.
    pub is_followed: bool,
    /// See [`AtmosphereSpec::pressure_gradient`].
    pub pressure_gradient: [T; 2],
    /// Where the weather of a copy begins in [`State::air`](crate::State::air), if it can be
    /// other than the standard.
    place: Option<usize>,
}

impl AtmosphereSpec {
    pub(super) fn check<T: Real>(&self, options: &Options<f64>) -> Result<(), String> {
        // The commands of rotors refer to this density, and the others are a share of it.
        if T::from_f64(options.air_density) <= T::ZERO {
            return Err("the air density of the options must be above zero".into());
        }
        let Self { weather, pressure_gradient } = self;
        if !fits::<T>(&weather.to_array()) || !fits::<T>(pressure_gradient) {
            return Err("its numbers must be finite".into());
        }
        let limited = weather.limited();
        if [limited.temperature_offset, limited.graded_offset]
            != [weather.temperature_offset, weather.graded_offset]
        {
            let most = Weather::<T>::MOST_OFFSET;
            return Err(format!("an offset of the temperature must be from -{most} to {most} K"));
        }
        if limited.sea_level_pressure != weather.sea_level_pressure {
            return Err("the pressure at sea level must be from 1 to 10000 hPa".into());
        }
        if limited.vapor != weather.vapor {
            let most = Weather::<T>::MOST_VAPOR;
            return Err(format!("the vapour must be from 0 to {most} of the mass of dry air"));
        }
        Ok(())
    }
}

impl<T: Real> Atmosphere<T> {
    pub(super) fn new(
        spec: Option<&AtmosphereSpec>,
        options: &Options<f64>,
        plan: &mut Plan<T>,
    ) -> Self {
        let numbers = |spec: &AtmosphereSpec| spec.weather.to_array().map(T::from_f64);
        Self {
            altitude: T::from_f64(options.place.unwrap_or_default().altitude),
            is_followed: spec.is_some(),
            pressure_gradient: spec
                .map_or([0.0; 2], |spec| spec.pressure_gradient)
                .map(T::from_f64),
            place: spec.map(|spec| plan.keep(numbers(spec)).start),
        }
    }

    /// The weather of a copy with these numbers in [`State::air`](crate::State::air). `None` if
    /// the model has only standard days.
    #[inline]
    #[must_use]
    pub fn weather(&self, air: &[T]) -> Option<Weather<T>> {
        let &[temperature_offset, graded_offset, sea_level_pressure, vapor] =
            air.get(self.place?..)?.first_chunk()?;
        Some(Weather { temperature_offset, graded_offset, sea_level_pressure, vapor })
    }

    /// Where these four numbers begin, in the order of [`Weather`].
    #[must_use]
    pub fn weather_place(&self) -> Option<usize> {
        self.place
    }
}

/// A value of the weather with a name of JSBSim. Where nothing else is said, it is that at the
/// centre of mass of a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum WeatherValue {
    /// See [`Weather::temperature_offset`], in K.
    TemperatureOffset,
    /// See [`Weather::graded_offset`], in K.
    GradedOffset,
    /// The pressure at sea level, in Pa.
    SeaLevelPressure,
    /// The temperature at sea level, in K.
    SeaLevelTemperature,
    /// The density of dry air at sea level, in kg/m^3.
    SeaLevelDensity,
    /// The speed of sound in dry air at sea level, in m/s.
    SeaLevelSound,
    /// The temperature as a share of that at sea level.
    TemperatureRatio,
    /// The pressure as a share of that at sea level.
    PressureRatio,
    /// The density as a share of that at sea level.
    DensityRatio,
    /// The speed of sound as a share of that at sea level.
    SoundRatio,
    /// The altitude with this density on a standard day, in m.
    DensityAltitude,
    /// The altitude with this pressure on a standard day, in m.
    PressureAltitude,
    /// See [`Weather::vapor`]. It can be more than the air can hold.
    Vapor,
    /// The pressure of the vapour as a share of the largest possible one.
    Humidity,
    /// The temperature at which the vapour would begin to condense, in K.
    DewPoint,
    /// The pressure of the vapour, in Pa.
    VaporPressure,
    /// The largest pressure that vapour can have at this temperature, in Pa.
    SaturationPressure,
}

impl WeatherValue {
    pub(super) fn description(self) -> &'static str {
        match self {
            Self::TemperatureOffset => "How much warmer the air is at every altitude",
            Self::GradedOffset => {
                "How much warmer the air is at sea level in addition, fading out up to 91 km"
            }
            Self::SeaLevelPressure => "Pressure at sea level",
            Self::SeaLevelTemperature => "Temperature at sea level",
            Self::SeaLevelDensity => "Density of dry air at sea level",
            Self::SeaLevelSound => "Speed of sound in dry air at sea level",
            Self::TemperatureRatio => "Temperature as a share of that at sea level",
            Self::PressureRatio => "Pressure as a share of that at sea level",
            Self::DensityRatio => "Density as a share of that at sea level",
            Self::SoundRatio => "Speed of sound as a share of that at sea level",
            Self::DensityAltitude => "Altitude with this density on a standard day",
            Self::PressureAltitude => "Altitude with this pressure on a standard day",
            Self::Vapor => "Mass of vapour for each mass of dry air, where the air can hold it",
            Self::Humidity => "Relative humidity",
            Self::DewPoint => "Temperature at which the vapour begins to condense",
            Self::VaporPressure => "Pressure of the vapour",
            Self::SaturationPressure => "Largest pressure that vapour can have at this temperature",
        }
    }

    pub(super) fn slot<T: Real>(self, air: &AirModel<T>) -> Option<AirSlot> {
        let first = air.atmosphere.place?;
        let number = match self {
            Self::TemperatureOffset => 0,
            Self::GradedOffset => 1,
            // With a gradient, what is shown is not what is kept.
            Self::SeaLevelPressure if air.atmosphere.pressure_gradient == [T::ZERO; 2] => 2,
            Self::Vapor => 3,
            _ => return None,
        };
        Some(AirSlot { place: first + number, factor: 1.0, offset: 0.0 })
    }
}

const PPM: Unit = Unit("ppm", 1e-6);
const PERCENT: Unit = Unit("%", 1e-2);

const fn name(name: &'static str, unit: Unit, value: WeatherValue) -> Name {
    air_name(name, unit, AirValue::Weather(value))
}

pub(super) const NAMES: &[Name] = &[
    name("atmosphere/delta-T", RANKINE, WeatherValue::TemperatureOffset).writable(),
    name("atmosphere/SL-graded-delta-T", RANKINE, WeatherValue::GradedOffset).writable(),
    name("atmosphere/P-sl-psf", PSF, WeatherValue::SeaLevelPressure).writable(),
    name("atmosphere/T-sl-R", RANKINE, WeatherValue::SeaLevelTemperature),
    name("atmosphere/rho-sl-slugs_ft3", SLUG_FT3, WeatherValue::SeaLevelDensity),
    name("atmosphere/a-sl-fps", FPS, WeatherValue::SeaLevelSound),
    name("atmosphere/theta", ONE, WeatherValue::TemperatureRatio),
    name("atmosphere/delta", ONE, WeatherValue::PressureRatio),
    name("atmosphere/sigma", ONE, WeatherValue::DensityRatio),
    name("atmosphere/a-ratio", ONE, WeatherValue::SoundRatio),
    name("atmosphere/density-altitude", FT, WeatherValue::DensityAltitude),
    name("atmosphere/pressure-altitude", FT, WeatherValue::PressureAltitude),
    name("atmosphere/vapor-fraction-ppm", PPM, WeatherValue::Vapor).writable(),
    name("atmosphere/RH", PERCENT, WeatherValue::Humidity),
    name("atmosphere/dew-point-R", RANKINE, WeatherValue::DewPoint),
    name("atmosphere/vapor-pressure-psf", PSF, WeatherValue::VaporPressure),
    name("atmosphere/saturated-vapor-pressure-psf", PSF, WeatherValue::SaturationPressure),
];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::air::AirPart;
    use crate::{Element, ModelBuilder, Place, State};

    #[test]
    fn each_copy_starts_with_the_weather_of_the_model() {
        let mut builder = ModelBuilder::new();
        builder.air.own = vec![7.0];
        let model = builder.build::<f64>().unwrap();
        // A model without an atmosphere keeps nothing of it.
        assert_eq!(model.air().atmosphere.weather(&State::new(&model).air), None);

        let weather = Weather { temperature_offset: 20.0, vapor: 0.01, ..Weather::default() };
        builder.air.atmosphere = Some(AtmosphereSpec { weather, pressure_gradient: [1e-3, 0.0] });
        builder.options.place = Some(Place { altitude: 300.0, ..Place::default() });
        let model = builder.build::<f64>().unwrap();
        let air = State::new(&model).air;
        assert_eq!(air, [20.0, 0.0, 101_325.0, 0.01, 7.0]);
        let atmosphere = model.air().atmosphere;
        assert_eq!(atmosphere.weather(&air), Some(weather));
        assert_eq!((atmosphere.altitude, atmosphere.pressure_gradient), (300.0, [1e-3, 0.0]));
        assert_eq!(atmosphere.weather(&[]), None);
    }

    #[test]
    fn a_weather_has_limits() {
        for (change, text) in [
            (
                (|spec| spec.weather.temperature_offset = 91.0) as fn(&mut AtmosphereSpec),
                "from -90 to 90 K",
            ),
            (|spec| spec.weather.graded_offset = -91.0, "from -90 to 90 K"),
            (|spec| spec.weather.graded_offset = f64::NAN, "must be finite"),
            (|spec| spec.weather.sea_level_pressure = 50.0, "from 1 to 10000 hPa"),
            (|spec| spec.weather.vapor = -1e-9, "from 0 to 0.035"),
            (|spec| spec.pressure_gradient[1] = f64::INFINITY, "must be finite"),
        ] {
            let mut spec = AtmosphereSpec::default();
            change(&mut spec);
            let mut builder = ModelBuilder::new();
            builder.air.atmosphere = Some(spec);
            let problem = builder.build::<f64>().unwrap_err();
            assert_eq!(problem.element(), Element::Air(AirPart::Atmosphere));
            assert!(problem.to_string().contains(text), "{problem}");
        }
        let wild = Weather {
            temperature_offset: f64::NEG_INFINITY,
            graded_offset: 1e9,
            sea_level_pressure: 0.0,
            vapor: 2.0,
        };
        let limited = Weather {
            temperature_offset: -90.0,
            graded_offset: 90.0,
            sea_level_pressure: 100.0,
            vapor: 0.035,
        };
        assert_eq!(wild.limited(), limited);
        assert_eq!(limited.limited(), limited);
    }
}
