//! Random errors against their definitions in IEEE Std 952-1997, annex C.
//!
//! All random numbers follow from fixed seeds, so these tests give the same result in every
//! run. The tolerances still are those that a sample of this size needs.

use rustaerial_math::{Real, Vec3};
use rustaerial_model::{BodyHandle, SensorErrors, SensorKind, SensorSpec};

use crate::{Copy, origin, sensor, wheel};

/// Gyroscopes that do not turn, so that they show nothing but errors.
fn still<T: Real>(timestep: f64, sensors: &[(SensorErrors, f64)]) -> Copy<T> {
    let (mut builder, _) = wheel(0.0, timestep);
    for &(errors, period) in sensors {
        let mut spec = sensor(SensorKind::Gyroscope, origin(BodyHandle::WORLD));
        spec.timing.period = period;
        builder.add_sensor(SensorSpec { errors, ..spec });
    }
    Copy::new(&builder)
}

/// The Allan deviation of a signal, from pairs of neighbouring averages over the same time.
struct Allan {
    /// The steps of each average.
    steps: usize,
    seen: usize,
    sum: f64,
    last: Option<f64>,
    squares: f64,
    pairs: f64,
}

impl Allan {
    fn new(steps: usize) -> Self {
        Self { steps, seen: 0, sum: 0.0, last: None, squares: 0.0, pairs: 0.0 }
    }

    fn add(&mut self, value: f64) {
        self.sum += value;
        self.seen += 1;
        if self.seen < self.steps {
            return;
        }
        let mean = self.sum / f64::from(u32::try_from(self.steps).unwrap());
        if let Some(last) = self.last {
            self.squares += (mean - last).powi(2);
            self.pairs += 1.0;
        }
        (self.last, self.sum, self.seen) = (Some(mean), 0.0, 0);
    }
}

/// The Allan deviation of several signals together.
fn deviation<'a>(signals: impl Iterator<Item = &'a Allan>) -> f64 {
    let (squares, pairs) =
        signals.fold((0.0, 0.0), |sum, one| (sum.0 + one.squares, sum.1 + one.pairs));
    (squares / (2.0 * pairs)).sqrt()
}

fn noise_has_the_stated_density<T: Real>() {
    let density = Vec3::new(1e-3, 2e-3, 5e-3);
    let errors = SensorErrors { noise_density: density, ..Default::default() };
    // In every step, 100 times per second, and 120 times, which is no whole number of steps.
    let mut copy = still::<T>(0.002, &[(errors, 0.0), (errors, 0.01), (errors, 1.0 / 120.0)]);
    let mut allan: Vec<_> = (0..9).map(|_| [Allan::new(500), Allan::new(5000)]).collect();
    // One hour.
    for _ in 0..1_800_000 {
        for (value, allan) in copy.step().iter().zip(&mut allan) {
            for allan in allan {
                allan.add(value.to_f64());
            }
        }
    }
    for (index, [second, ten]) in allan.iter().enumerate() {
        let density = density.to_array()[index % 3];
        let ratio = deviation([second].into_iter()) / density;
        assert!((ratio - 1.0).abs() < 0.05, "output {index}: {ratio}");
        // It falls with the root of the time. There are only 360 averages here.
        let ratio = deviation([ten].into_iter()) / density * 10.0_f64.sqrt();
        assert!((ratio - 1.0).abs() < 0.15, "output {index}: {ratio}");
    }
}

#[test]
fn over_an_hour_noise_has_the_stated_density() {
    noise_has_the_stated_density::<f64>();
}

#[test]
fn over_an_hour_noise_has_the_stated_density_in_32_bit() {
    noise_has_the_stated_density::<f32>();
}

#[test]
fn instability_and_drift_have_the_stated_allan_deviation() {
    let none = SensorErrors::default();
    let (instability, drift) = (Vec3::splat(2e-4), Vec3::splat(3e-5));
    let mut sensors = vec![(SensorErrors { instability, ..none }, 0.0); 16];
    sensors.extend(vec![(SensorErrors { drift, ..none }, 0.0); 16]);
    let mut copy = still::<f64>(0.1, &sensors);
    // From 3 s to 10 minutes.
    let times = [30, 100, 300, 1000, 3000, 6000];
    let mut allan: Vec<_> = (0..96).map(|_| times.map(Allan::new)).collect();
    // Ten hours, in which 48 signals have together 2,880 averages over 10 minutes.
    for _ in 0..360_000 {
        for (value, allan) in copy.step().iter().zip(&mut allan) {
            for allan in allan {
                allan.add(*value);
            }
        }
    }
    for (index, steps) in times.into_iter().enumerate() {
        let of = |signals: &[[Allan; 6]]| deviation(signals.iter().map(|allan| &allan[index]));
        let floor = (2.0 * 2.0_f64.ln() / std::f64::consts::PI).sqrt() * 2e-4;
        let ratio = of(&allan[..48]) / floor;
        // 6 % from the four processes, the rest from chance.
        assert!((ratio - 1.0).abs() < 0.09, "instability, {steps} steps: {ratio}");
        let time = f64::from(u32::try_from(steps).unwrap()) * 0.1;
        let ratio = of(&allan[48..]) / (3e-5 * (time / 3.0).sqrt());
        assert!((ratio - 1.0).abs() < 0.05, "drift, {steps} steps: {ratio}");
    }
}

fn correlation(a: &[f64], b: &[f64]) -> f64 {
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
    dot(a, b) / (dot(a, a) * dot(b, b)).sqrt()
}

#[test]
fn noise_is_normal_and_independent() {
    const COUNT: u32 = 100_000;
    // Both kinds of noise together: 0.3 and 0.4 make 0.5.
    let errors = SensorErrors {
        noise: Vec3::splat(0.3),
        noise_density: Vec3::splat(0.4 * 0.002_f64.sqrt()),
        ..SensorErrors::default()
    };
    let mut signals: Vec<Vec<f64>> = Vec::new();
    // Two sensors with three axes, in two copies and with two seeds.
    for (seed, number) in [(0, 0), (0, 1), (1, 0)] {
        let mut copy = still::<f64>(0.002, &[(errors, 0.0); 2]);
        (copy.state.key.seed, copy.state.key.copy) = (seed, number);
        let first = signals.len();
        signals.resize(first + 6, Vec::new());
        for _ in 0..COUNT {
            for (value, signal) in copy.step().iter().zip(&mut signals[first..]) {
                signal.push(*value);
            }
        }
    }
    let count = f64::from(COUNT);
    for (index, signal) in signals.iter().enumerate() {
        let mean = signal.iter().sum::<f64>() / count;
        assert!(mean.abs() < 4.0 * 0.5 / count.sqrt(), "{index}: {mean}");
        // How many are farther out than one, two and three standard deviations.
        for (limit, share) in [(0.5, 0.317_311), (1.0, 0.045_500), (1.5, 0.002_700)] {
            let far = signal.iter().filter(|value| value.abs() > limit).count();
            let far = f64::from(u32::try_from(far).unwrap()) / count;
            let error = (share * (1.0 - share) / count).sqrt();
            assert!((far - share).abs() < 4.0 * error, "{index}: {far} instead of {share}");
        }
        // Neighbours in time, and all other signals.
        let next = correlation(&signal[1..], &signal[..signal.len() - 1]);
        assert!(next.abs() < 4.0 / count.sqrt(), "{index}: {next}");
        for (other, signal_two) in signals[..index].iter().enumerate() {
            let both = correlation(signal, signal_two);
            // Of 153 pairs one can be a little farther out.
            assert!(both.abs() < 4.5 / count.sqrt(), "{index} and {other}: {both}");
        }
    }
}

#[test]
fn the_bias_at_the_start_differs_between_copies_and_after_a_reset() {
    let errors = SensorErrors {
        bias: Vec3::splat(1.0),
        bias_deviation: Vec3::splat(0.1),
        ..SensorErrors::default()
    };
    let mut copy = still::<f64>(0.002, &[(errors, 0.0)]);
    let start = copy.state.clone();
    let mut signals = [const { Vec::new() }; 2];
    for (steps, signal) in [0, 1000].into_iter().zip(&mut signals) {
        for number in 0..3000 {
            copy.state.clone_from(&start);
            copy.state.key.copy = number;
            copy.state.steps = steps;
            let shown = copy.step().to_vec();
            signal.extend(shown.iter().map(|value| value - 1.0));
            // It stays afterwards.
            assert_eq!(copy.step(), shown);
        }
    }
    for signal in &signals {
        let square = signal.iter().map(|value| value * value).sum::<f64>() / 9000.0;
        // Four standard errors of 9000 numbers.
        assert!((square.sqrt() / 0.1 - 1.0).abs() < 0.03, "{square}");
    }
    let [first, second] = &signals;
    assert!(correlation(first, second).abs() < 4.0 / 9000.0_f64.sqrt());
}

#[test]
fn the_same_seed_gives_the_same_readings() {
    let errors = SensorErrors {
        bias_deviation: Vec3::splat(0.1),
        noise_density: Vec3::splat(0.01),
        instability: Vec3::splat(0.01),
        drift: Vec3::splat(0.01),
        ..SensorErrors::default()
    };
    let run = |seed, sensors: usize| {
        let mut copy = still::<f64>(0.002, &vec![(errors, 0.005); sensors]);
        copy.state.key.seed = seed;
        (0..100).flat_map(|_| copy.step()[..3].to_vec()).collect::<Vec<_>>()
    };
    assert_eq!(run(5, 1), run(5, 1));
    assert_ne!(run(5, 1), run(6, 1));
    // Another sensor after it changes nothing.
    assert_eq!(run(5, 1), run(5, 2));
}
