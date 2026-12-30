//! What a described sensor must fulfil.

use rustaerial_math::{Real, Vec3};

use super::compiled::{self, in_steps, sizes};
use crate::builder::fits_and_not_negative;
use crate::{Range, SensorErrors, SensorForm, SensorSpec, SensorTiming};

/// Settings above this are mistakes. Together with the limit for what a sensor may
/// measure it makes sure that no reading is infinite, not even in 32 bit.
const LARGEST: f64 = 1e12;
/// So that [`SENSOR_CLOCK`](crate::SENSOR_CLOCK) tells all measurements apart that a
/// sensor keeps.
const LONGEST: f64 = (1 << 21) as f64;
/// The random numbers have places for more, but a copy should fit into memory.
const MOST_VALUES: usize = 1 << 20;
const MOST_MEMORY: usize = 1 << 24;

/// Checks a sensor without its target, for steps of this length, which must be valid.
pub(crate) fn check_sensor<T: Real>(spec: &SensorSpec, timestep: f64) -> Result<(), String> {
    let info = spec.kind.info();
    if info.size == 0 {
        return Err("it must tell at least one thing".into());
    }
    check_errors::<T>(&spec.errors, info.form)?;
    check_timing(&spec.timing, timestep)?;
    // Extreme timesteps could still make them too large.
    let chain = compiled::chain::<f64>(spec, 0, timestep);
    let is_small = |v: Vec3<f64>| v.to_array().iter().all(|value| *value <= 1e24);
    if !is_small(chain.noise) || !is_small(chain.drift) {
        return Err("noise and drift are too large for this timestep and period".into());
    }
    Ok(())
}

/// Checks that all sensors together are not too large, and names the first that is too
/// much. They must be valid.
pub(crate) fn check_sizes_of_all(
    sensors: &[SensorSpec],
    timestep: f64,
) -> Result<(), (usize, &'static str)> {
    let (mut values, mut memory) = (0, 0);
    for (number, spec) in sensors.iter().enumerate() {
        values += spec.kind.info().size;
        memory += sizes(spec, timestep).memory;
        if values > MOST_VALUES {
            return Err((number, "all sensors up to here give more than 1,048,576 numbers"));
        }
        if memory > MOST_MEMORY {
            let problem = "all sensors up to here must remember more than 16,777,216 numbers; a \
                           shorter delay or a longer period needs fewer";
            return Err((number, problem));
        }
    }
    Ok(())
}

fn check_errors<T: Real>(errors: &SensorErrors, form: SensorForm) -> Result<(), &'static str> {
    let SensorErrors {
        scale,
        misalignment,
        bias,
        bias_deviation,
        noise,
        noise_density,
        instability,
        drift,
        range,
        resolution,
    } = errors;
    let is_small = |v: &Vec3<f64>| v.to_array().iter().all(|value| value.abs() <= LARGEST);
    if ![scale, misalignment, bias].into_iter().all(is_small) {
        return Err("scale, misalignment and bias must be numbers of at most 1e12");
    }
    let sizes = [bias_deviation, noise, noise_density, instability, drift];
    let is_size = |v: &&Vec3<f64>| is_small(v) && fits_and_not_negative::<T>(&v.to_array());
    if !sizes.iter().all(is_size) {
        return Err("noise, bias deviation, instability and drift must be from 0 to 1e12");
    }
    let turns = matches!(form, SensorForm::Direction | SensorForm::Attitude);
    if turns && *scale != Vec3::splat(1.0) {
        return Err("a direction or attitude has no scale");
    }
    let has_axes = turns || form == SensorForm::Vectors;
    if !has_axes && *misalignment != Vec3::ZERO {
        return Err("this sensor has no axes that could be misaligned");
    }
    if let Some(range) = range {
        // Infinite is fine for one that is open on one side.
        let Range { lower, upper } = range.cast::<T>();
        let is_inside = range.lower <= LARGEST && range.upper >= -LARGEST;
        if turns {
            return Err("a direction or attitude has no range");
        }
        if lower >= upper || !is_inside {
            return Err("the range must go from a smaller to a larger number");
        }
    }
    if !(0.0..=LARGEST).contains(resolution) {
        return Err("the resolution must be from 0 to 1e12");
    }
    Ok(())
}

fn check_timing(timing: &SensorTiming, timestep: f64) -> Result<(), &'static str> {
    let SensorTiming { period, phase, delay, interpolation: _, history } = *timing;
    let is_time = |time: f64| time >= 0.0 && in_steps(time, timestep) <= LONGEST;
    if !is_time(period) || !is_time(delay) {
        return Err("period and delay must be from 0 to 2,097,152 steps");
    }
    if !(phase <= 0.0 && (phase > -period || phase == 0.0)) {
        return Err("the phase must be above minus the period, and at most 0");
    }
    if history == Some(0) && delay > 0.0 {
        return Err("a sensor with a delay must keep at least one measurement");
    }
    Ok(())
}
