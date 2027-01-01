//! Turbulence, gusts and the weather. Each environment draws its own.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::State;
use rustaerial_model::air::{
    AirSpec, AirValue, AtmosphereSpec, GustAxes, GustMemory, GustSpec, TurbulenceKind,
    TurbulenceSpec, Weather, WeatherValue,
};

use crate::registry::{Entry, Randomise};
use crate::settings::Value;
use crate::{Distribution, Draw, EnvError, Setup, TermSpec};

const TURBULENCE: &str = "turbulence";
const GUST: &str = "gust";
const WEATHER: &str = "weather";

pub(super) fn list<T: Real>() -> Vec<Entry<T, dyn Randomise<T>>> {
    vec![
        Entry {
            name: TURBULENCE,
            summary: "Turbulence like that in a wind of `wind_speed` in m/s, 6 m above the ground; \
                      `severity`, from 0 to 7, counts high up. A model without turbulence gets \
                      that of Dryden",
            make: |settings, setup| {
                let wind_speed = Distribution::read(settings, "wind_speed", [0.0, 8.0], SPEED)?;
                let severity = Distribution::read(settings, "severity", 3.0, [0.0, 7.0])?;
                let air = setup.model.air();
                let Some(turbulence) = &air.turbulence else {
                    return Err(settings.error("the model has no turbulence"));
                };
                // Only the spectra have these two settings. The others would stay as they are,
                // without a word.
                let kind = turbulence.settings(&air.start).kind;
                if matches!(kind, TurbulenceKind::Culp | TurbulenceKind::Calm) {
                    return Err(settings.error(
                        "the turbulence of the model does not depend on a wind speed or severity; \
                         give it the model 'dryden' or 'von_karman', or leave out this term",
                    ));
                }
                let place = turbulence.settings_place();
                Ok(Box::new(Turbulence { place, wind_speed, severity }))
            },
        },
        Entry {
            name: GUST,
            summary: "A gust from any side that comes `time` seconds after the start, with `speed` \
                      in m/s and `climb` upwards. It takes `rise` s to grow, stays for `hold` s, \
                      and falls in `fall` s. Another gust needs another `number`",
            make: |settings, setup| {
                let most = u32::try_from(GustSpec::MOST).unwrap_or(1);
                let number = settings.whole("number", 1, [1, most])? as usize;
                let speed = Distribution::read(settings, "speed", [0.0, 5.0], SPEED)?;
                let climb = Distribution::read(settings, "climb", 0.0, [-SPEED[1], SPEED[1]])?;
                let mut time = |name, default: [f64; 2]| {
                    Distribution::read(settings, name, default, [0.0, 1e6])
                };
                let times = [
                    (GustMemory::START, time("time", [0.0, 5.0])?),
                    (GustMemory::RISE, time("rise", [0.2, 1.0])?),
                    (GustMemory::HOLD, time("hold", [0.0, 1.0])?),
                    (GustMemory::FALL, time("fall", [0.2, 1.0])?),
                ];
                let Some(gust) = setup.model.air().gusts.get(number - 1) else {
                    return Err(settings.error(format!("the model has no gust {number}")));
                };
                Ok(Box::new(Gust { place: gust.place(), speed, climb, times }))
            },
        },
        Entry {
            name: WEATHER,
            summary: "A day that is warmer by `temperature_offset` in K than the standard one, \
                      with `sea_level_pressure` in Pa. The density of the air then follows the \
                      altitude",
            make: |settings, setup| {
                let most = Weather::<f64>::MOST_OFFSET;
                let warmer = Distribution::read(
                    settings,
                    "temperature_offset",
                    [-15.0, 20.0],
                    [-most, most],
                )?;
                let pressure = Distribution::read(
                    settings,
                    "sea_level_pressure",
                    [98_000.0, 104_000.0],
                    Weather::<f64>::PRESSURES,
                )?;
                let numbers = [
                    (AirValue::Weather(WeatherValue::TemperatureOffset), warmer),
                    (AirValue::Weather(WeatherValue::SeaLevelPressure), pressure),
                ];
                // Both are kept in SI units.
                let air = setup.model.air();
                let place = |(value, distribution): (AirValue, Distribution)| {
                    Some((value.slot(air)?.place, distribution))
                };
                let [Some(warmer), Some(pressure)] = numbers.map(place) else {
                    return Err(settings.error("the model has no atmosphere"));
                };
                Ok(Box::new(WeatherOf([warmer, pressure])))
            },
        },
    ]
}

/// No wind on Earth is faster.
const SPEED: [f64; 2] = [0.0, 150.0];

/// Gives a model what these terms change, if it has none. So any vehicle can be flown outdoors
/// without another file.
///
/// # Errors
///
/// When two terms want the same gust.
pub(crate) fn prepare(terms: &[TermSpec], air: &mut AirSpec) -> Result<(), EnvError> {
    let number = |term: &TermSpec| match term.settings.get("number") {
        Some(Value::Number(number)) => *number,
        _ => 1.0,
    };
    for (index, term) in terms.iter().enumerate() {
        match &term.term[..] {
            TURBULENCE => _ = air.turbulence.get_or_insert_with(TurbulenceSpec::default),
            WEATHER => _ = air.atmosphere.get_or_insert_with(AtmosphereSpec::default),
            GUST => {
                let wanted = number(term);
                let mut others = terms[..index].iter().filter(|other| other.term == GUST);
                if others.any(|other| number(other) == wanted) {
                    let problem = "another one has this gust; give this one another 'number'";
                    return Err(EnvError::task(&format!("random '{}'", term.label()), problem));
                }
                // What is no number from 1 on is an error of the term.
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "few")]
                let wanted = (wanted as usize).min(GustSpec::MOST);
                while air.gusts.len() < wanted {
                    air.gusts.push(GustSpec { start: None, ..GustSpec::default() });
                }
            }
            _ => {}
        }
    }
    Ok(())
}

struct Turbulence {
    /// Where its settings are in the numbers of the air.
    place: usize,
    wind_speed: Distribution,
    severity: Distribution,
}

impl<T: Real> Randomise<T> for Turbulence {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        let mut draw = draw.clone();
        // The first is its kind.
        state.air[self.place + 1] = self.wind_speed.draw(&mut draw);
        state.air[self.place + 2] = self.severity.draw(&mut draw);
    }
}

struct Gust {
    /// Where its numbers are in those of the air.
    place: usize,
    speed: Distribution,
    climb: Distribution,
    /// Places behind the first one, and what they get.
    times: [(usize, Distribution); 4],
}

impl<T: Real> Randomise<T> for Gust {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        let mut draw = draw.clone();
        let numbers = &mut state.air[self.place..][..GustMemory::COUNT];
        let speed: T = self.speed.draw(&mut draw);
        let climb = self.climb.draw(&mut draw);
        let (y, x) = draw.uniform([-T::PI, T::PI]).sin_cos();
        let velocity = Vec3::new(x * speed, y * speed, climb);
        numbers[GustMemory::SPEED] = velocity.norm();
        numbers[GustMemory::DIRECTION..][..3].copy_from_slice(&velocity.to_array());
        numbers[GustMemory::AXES] = T::from_f64(GustAxes::World.number());
        for (place, time) in &self.times {
            numbers[*place] = time.draw(&mut draw);
        }
    }
}

/// Places in the numbers of the air, and what they get.
struct WeatherOf([(usize, Distribution); 2]);

impl<T: Real> Randomise<T> for WeatherOf {
    fn start(&self, _: &Setup<T>, draw: &Draw, state: &mut State<T>) {
        let mut draw = draw.clone();
        for (place, distribution) in &self.0 {
            state.air[*place] = distribution.draw(&mut draw);
        }
    }
}
