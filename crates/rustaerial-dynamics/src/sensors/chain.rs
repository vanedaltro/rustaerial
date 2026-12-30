//! From the true value to the measurement of one sensor.
//! [`SensorErrors`](rustaerial_model::SensorErrors) explains each part.

use rustaerial_math::{Quat, Random, Real, Vec3};
use rustaerial_model::{
    Mapping, Range, SENSOR_STREAM, SLOW_PROCESSES, Sensor, SensorFault, SensorKind, SensorMemory,
    SlowNoise,
};

/// What random numbers depend on besides the sensor.
#[derive(Clone, Copy)]
pub(super) struct Moment {
    pub seed: u64,
    pub copy: u32,
    pub step: u64,
}

/// Turns the true `values` of a sensor into a measurement, and moves its bias on.
pub(super) fn apply<T: Real>(
    sensor: &Sensor<T>,
    fault: SensorFault<T>,
    moment: Moment,
    memory: &mut [T],
    values: &mut [T],
) {
    let chain = &sensor.chain;
    let extra = match fault {
        SensorFault::Biased(bias) => bias,
        _ => Vec3::ZERO,
    };
    let is_first = memory[SensorMemory::STARTED] < T::TWO;
    memory[SensorMemory::STARTED] = T::TWO;
    let count = sensor.error_count();
    let (biases, processes) = memory[SensorMemory::HEAD..].split_at_mut(count);
    let mut error = |index: usize| {
        let of = |setting: Vec3<T>| sensor.setting(setting, index);
        let bias = &mut biases[index];
        let mut sum = of(extra);
        let random = Numbers { moment, output: sensor.values.start + index };
        let (noise, walk) = (of(chain.noise), of(chain.drift));
        let start = of(chain.bias_deviation);
        if (noise, walk) != (T::ZERO, T::ZERO) || (is_first && start != T::ZERO) {
            let mut random = random.block(0);
            let [first, second] = random.normals::<T>();
            sum += noise * first;
            if !is_first {
                *bias += walk * second;
            } else if start != T::ZERO {
                *bias += start * random.normals::<T>()[0];
            }
        }
        if let Some(slow) = &chain.slow {
            let processes = &mut processes[index * SLOW_PROCESSES..][..SLOW_PROCESSES];
            sum += of(slow.size) * advance(slow, is_first, random, processes);
        }
        sum + *bias
    };
    let mut errors = |first: usize| Vec3::new(error(first), error(first + 1), error(first + 2));
    match &chain.mapping {
        Mapping::Axes(axes) => {
            for (index, vector) in values.as_chunks_mut().0.iter_mut().enumerate() {
                *vector = (*axes * Vec3::from_array(*vector) + errors(3 * index)).to_array();
            }
        }
        // Nothing is in sight, whatever the errors are.
        Mapping::Scale(_) if sensor.kind == SensorKind::RangeFinder && values[0] < T::ZERO => {
            error(0);
            return;
        }
        Mapping::Scale(scale) => {
            for (index, value) in values.iter_mut().enumerate() {
                *value = *value * *scale + error(index);
            }
        }
        Mapping::Direction(turn) => {
            let turn = turned_by(errors(0)) * *turn;
            let truth = Vec3::new(values[0], values[1], values[2]);
            values.copy_from_slice(&turn.rotate(truth).to_array());
        }
        Mapping::Attitude(turn) => {
            let turn = *turn * turned_by(errors(0));
            let truth = Quat::new(values[0], values[1], values[2], values[3]);
            values.copy_from_slice(&(truth * turn).normalized().to_array());
        }
    }
    for value in values {
        *value = limited(sensor, *value);
    }
}

/// The turn that the errors of an attitude or direction make. Angles above 1e12 rad say
/// nothing, and in 32 bit the square of a much larger one would be infinite. So they stop
/// there.
fn turned_by<T: Real>(errors: Vec3<T>) -> Quat<T> {
    let most = T::from_f64(1e12);
    let range = Range { lower: -most, upper: most };
    Quat::from_rotation_vector(Vec3::from_array(errors.to_array().map(|error| range.clamp(error))))
}

/// Moves the processes of the slow noise on, and gives their sum.
fn advance<T: Real>(
    slow: &SlowNoise<T>,
    is_first: bool,
    random: Numbers,
    processes: &mut [T],
) -> T {
    let mut random = random.block(1);
    let ([a, b], [c, d]) = (random.normals::<T>(), random.normals::<T>());
    let mut sum = T::ZERO;
    for ((process, normal), (decay, kick)) in
        processes.iter_mut().zip([a, b, c, d]).zip(slow.decay.iter().zip(&slow.kick))
    {
        if is_first {
            // As if it had run forever.
            *process = normal;
        } else {
            *process += *kick * normal - *decay * *process;
        }
        sum += *process;
    }
    sum
}

/// Applies range and resolution. Rounding cannot leave the range.
fn limited<T: Real>(sensor: &Sensor<T>, value: T) -> T {
    let clamp = |value: T| sensor.chain.range.map_or(value, |range| range.clamp(value));
    let value = clamp(value);
    let resolution = sensor.chain.resolution;
    if resolution == T::ZERO {
        return value;
    }
    let steps = (value / resolution + T::HALF).floor() * resolution;
    // A very fine resolution can be too much for the division, and does nothing then.
    if steps.is_finite() { clamp(steps) } else { value }
}

/// The random numbers of one measurement of one output.
#[derive(Clone, Copy)]
struct Numbers {
    moment: Moment,
    output: usize,
}

impl Numbers {
    /// Each output has two blocks of its own. The first is for the noise, the change of the
    /// bias, and the bias at the start, the second for the slow noise.
    #[allow(clippy::cast_possible_truncation, reason = "a model has fewer than 2^21 outputs")]
    fn block(self, block: u32) -> Random {
        let Moment { seed, copy, step } = self.moment;
        Random::new(seed, copy, step, SENSOR_STREAM).at_block(2 * self.output as u32 + block)
    }
}

#[cfg(test)]
mod tests {
    use rustaerial_model::{
        BodyHandle, ModelBuilder, MountSpec, SensorErrors, SensorSpec, SensorTargetSpec,
        SensorTiming,
    };

    use super::*;

    /// What a sensor with a bias of 0.1 rad about x and this mapping makes of the truth.
    fn measured<const N: usize>(mapping: Mapping<f64>, mut truth: [f64; N]) -> [f64; N] {
        let site =
            MountSpec { body: BodyHandle::WORLD, position: Vec3::ZERO, attitude: Quat::IDENTITY };
        let mut builder = ModelBuilder::new();
        builder.add_sensor(SensorSpec {
            name: String::new(),
            kind: SensorKind::Gyroscope,
            target: SensorTargetSpec::Site { site, reference: None },
            errors: SensorErrors { bias: Vec3::new(0.1, 0.0, 0.0), ..SensorErrors::default() },
            timing: SensorTiming::default(),
        });
        let model = builder.build::<f64>().unwrap();
        let mut sensor = model.sensors()[0].clone();
        (sensor.chain.mapping, sensor.values) = (mapping, 0..N);
        let mut memory = model.sensor_memory().to_vec();
        let moment = Moment { seed: 0, copy: 0, step: 0 };
        apply(&sensor, SensorFault::None, moment, &mut memory, &mut truth);
        truth
    }

    fn assert_close<const N: usize>(found: [f64; N], expected: [f64; N]) {
        let is_close = found.iter().zip(expected).all(|(a, b)| (a - b).abs() < 1e-15);
        assert!(is_close, "{found:?} instead of {expected:?}");
    }

    #[test]
    fn errors_turn_attitudes_and_directions() {
        let turn = |x: f64| Quat::from_rotation_vector(Vec3::new(x, 0.0, 0.0));
        // Misalignment and bias are about the same axis, so they add up.
        let found = measured(Mapping::Attitude(turn(0.2)), turn(0.4).to_array());
        assert_close(found, turn(0.7).to_array());
        let found = measured(Mapping::Direction(turn(0.2)), [0.0, 1.0, 0.0]);
        assert_close(found, [0.0, 0.3_f64.cos(), 0.3_f64.sin()]);
    }
}
