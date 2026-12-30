//! How long a step takes. `docs/benchmarks.md` has results and explains them.
//!
//! ```sh
//! cargo bench -p rustaerial-sim --bench stepping
//! ```
//!
//! `-- <word> ...` after that measures only the models with one of these in their name.
//!
//! Prints a Markdown table. Another program that runs at the same time slows
//! some measurements down. So all settings take turns, round after round, and
//! the table shows how much the rounds differ.

use std::env;
use std::hint::black_box;
use std::sync::Arc;
use std::thread::available_parallelism;
use std::time::{Duration, Instant};

use rustaerial_math::{Quat, Random, Real, Vec3};
use rustaerial_model::{
    ActuatorSpec, BatterySpec, BodyHandle, BodySpec, CoefficientSpec, DragSpec, Integrator,
    JointKind, JointSpec, MassProperties, Model, ModelBuilder, Motor, MountSpec, Range,
    RotorCommand, RotorDrive, RotorSpec, SensorErrors, SensorKind, SensorSpec, SensorTargetSpec,
    SensorTiming, ShapeSpec, Solid, Spin, TargetSpec,
};
use rustaerial_sim::Simulation;

const ROUNDS: usize = 25;
/// How long one measurement should take. Much longer than the clock and the
/// start of the threads need, and short enough to fit between other programs.
const TARGET: Duration = Duration::from_millis(30);
/// Steps for each call. A learning task often makes about 10 steps for each
/// decision. A single copy gets more, as in a plain simulation.
const STEPS_IN_BATCH: usize = 10;
const STEPS_ALONE: usize = 1000;

fn body(kind: JointKind, position: Vec3<f64>) -> BodySpec {
    let is_free = kind == JointKind::Free;
    let mass = MassProperties {
        mass: if is_free { 1.2 } else { 0.1 },
        center: Vec3::new(0.01, 0.0, 0.02),
        principal: if is_free { Vec3::new(0.01, 0.012, 0.02) } else { Vec3::splat(1e-4) },
        ..MassProperties::default()
    };
    let joint = JointSpec {
        kind,
        axis: Vec3::new(0.0, 1.0, 0.0),
        damping: if is_free { 0.0 } else { 0.01 },
        ..JointSpec::default()
    };
    BodySpec { position, mass, joints: vec![joint], ..BodySpec::default() }
}

/// A free body, with `arms` chains of three hinges each.
fn model<T: Real>(arms: u8) -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    let base = builder.add_body(BodyHandle::WORLD, body(JointKind::Free, Vec3::ZERO));
    for arm in 0..arms {
        let start = Vec3::new(0.2 * f64::from(arm) - 0.2, 0.0, -0.05);
        let mut parent = builder.add_body(base, body(JointKind::Hinge, start));
        for _ in 0..2 {
            parent = builder.add_body(parent, body(JointKind::Hinge, Vec3::new(0.0, 0.0, -0.1)));
        }
    }
    Arc::new(builder.build().expect("the model is valid"))
}

/// The [`quadrotor`] with an accelerometer and a gyroscope. With `is_noisy`, they have
/// errors as in the data sheet of a small IMU, and a delay of 4 ms.
fn quadrotor_with_sensors<T: Real>(integrator: Integrator, is_noisy: bool) -> Arc<Model<T>> {
    let mut builder = quadrotor_builder(integrator, None);
    let body = builder.bodies().next().map_or(BodyHandle::WORLD, |(body, _)| body);
    for (kind, noise) in [(SensorKind::Accelerometer, 2e-3), (SensorKind::Gyroscope, 1e-4)] {
        let site = MountSpec { body, position: Vec3::ZERO, attitude: Quat::IDENTITY };
        let errors = SensorErrors {
            noise_density: Vec3::splat(noise),
            instability: Vec3::splat(noise * 0.1),
            bias_deviation: Vec3::splat(noise),
            ..SensorErrors::default()
        };
        let delay = if is_noisy { 0.004 } else { 0.0 };
        builder.add_sensor(SensorSpec {
            name: String::new(),
            kind,
            target: SensorTargetSpec::Site { site, reference: None },
            errors: if is_noisy { errors } else { SensorErrors::default() },
            timing: SensorTiming { delay, ..SensorTiming::default() },
        });
    }
    Arc::new(builder.build().expect("the model is valid"))
}

fn quadrotor<T: Real>(integrator: Integrator, floor: Option<f64>) -> Arc<Model<T>> {
    Arc::new(quadrotor_builder(integrator, floor).build().expect("the model is valid"))
}

/// The drone of `examples/quadrotor.xml` with its aerial block, but without its
/// sensors. With `floor`, it has its box, and a floor that far below that.
/// The crates below a file format cannot read the file.
fn quadrotor_builder(integrator: Integrator, floor: Option<f64>) -> ModelBuilder {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    let mut spec = body(JointKind::Free, Vec3::ZERO);
    spec.mass.center = Vec3::ZERO;
    spec.mass.principal = Vec3::new(0.01, 0.01, 0.02);
    let chassis = builder.add_body(BodyHandle::WORLD, spec);
    let battery = builder.add_battery(BatterySpec {
        name: "pack".into(),
        full_voltage: 16.8,
        empty_voltage: 12.8,
        capacity: 1.5 * 3600.0,
        resistance: 0.012,
    });
    let motor = Motor {
        speed_constant: 920.0 * std::f64::consts::TAU / 60.0,
        resistance: 0.12,
        no_load_current: 0.6,
        current_limit: None,
    };
    for (x, y, spin, yaw) in [
        (0.15, 0.15, Spin::Clockwise, 0.016),
        (-0.15, 0.15, Spin::Counterclockwise, -0.016),
        (-0.15, -0.15, Spin::Clockwise, 0.016),
        (0.15, -0.15, Spin::Counterclockwise, -0.016),
    ] {
        let position = Vec3::new(x, y, 0.02);
        let site = MountSpec { body: chassis, position, attitude: Quat::IDENTITY };
        let actuator = builder.add_actuator(ActuatorSpec {
            target: TargetSpec::Site { site, reference: None },
            gear: [0.0, 0.0, 1.0, 0.0, 0.0, yaw],
            control_range: Some(Range { lower: 0.0, upper: 8.0 }),
            ..ActuatorSpec::default()
        });
        builder.add_rotor(RotorSpec {
            name: String::new(),
            actuator,
            place: None,
            spin,
            command: RotorCommand::Thrust,
            diameter: 0.24,
            inertia: 4e-5,
            thrust: CoefficientSpec::Constant(0.11),
            power: CoefficientSpec::Constant(0.045),
            drive: RotorDrive::Motor { motor, battery },
        });
    }
    if let Some(below) = floor {
        let half_lengths = Vec3::new(0.1, 0.1, 0.02);
        let position = Vec3::new(0.0, 0.0, -half_lengths.z - below);
        builder.add_shape(ShapeSpec { position, ..ShapeSpec::default() });
        let solid = Solid::Box { half_lengths };
        builder.add_shape(ShapeSpec { body: chassis, solid, ..ShapeSpec::default() });
    }
    let area = Vec3::new(0.012, 0.012, 0.035);
    builder.add_drag(DragSpec { body: chassis, area, coefficient: 1.1 });
    builder
}

/// Six boxes on a floor, in rows of three, two and one. They begin a millimetre apart.
fn pile<T: Real>() -> Arc<Model<T>> {
    let mut builder = ModelBuilder::new();
    builder.add_shape(ShapeSpec::default());
    let solid = Solid::Box { half_lengths: Vec3::splat(0.1) };
    for (z, count) in [(0.101, 3_u8), (0.302, 2), (0.503, 1)] {
        for column in 0..count {
            let x = 0.21 * (f64::from(column) - 0.5 * f64::from(count - 1));
            let mass = MassProperties {
                mass: 1.0,
                principal: Vec3::splat(0.04 / 6.0),
                ..MassProperties::default()
            };
            let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
            let position = Vec3::new(x, 0.0, z);
            let spec = BodySpec { position, mass, joints, ..BodySpec::default() };
            let body = builder.add_body(BodyHandle::WORLD, spec);
            builder.add_shape(ShapeSpec { body, solid, ..ShapeSpec::default() });
        }
    }
    Arc::new(builder.build().expect("the model is valid"))
}

/// What the copies do.
#[derive(Clone, Copy)]
struct Motion {
    /// Each speed is a random number up to this one, in m/s or rad/s.
    spread: f64,
    /// The part of its weight that the motors of the drone carry.
    lift: f64,
    /// After so many steps, it begins again. Otherwise it goes on.
    length: Option<usize>,
}

const FLIGHT: Motion = Motion { spread: 0.5, lift: 1.0, length: None };
/// From 0.1 m, which takes 0.29 s, and then on the floor. See `contact_mujoco.py`.
const LANDING: Motion = Motion { spread: 0.1, lift: 0.75, length: Some(250) };
const PILE: Motion = Motion { spread: 0.1, lift: 0.0, length: Some(100) };

/// One line of the table.
struct Setting {
    name: String,
    copies: usize,
    steps: usize,
    calls: u32,
    /// Makes that many calls from the start, and returns their time.
    run: Box<dyn FnMut(u32) -> Duration>,
    /// Nanoseconds for each step of a copy, one number for each round.
    times: Vec<f64>,
}

impl Setting {
    fn new<T: Real>(
        name: &str,
        model: &Arc<Model<T>>,
        motion: Motion,
        copies: usize,
        threads: usize,
    ) -> Self {
        let mut simulation = Simulation::new(Arc::clone(model), copies)
            .and_then(|simulation| simulation.with_threads(threads))
            .expect("there is enough memory");
        let mut random = Random::new(1, 0, 0, 0);
        for copy in 0..copies {
            let mut copy = simulation.states_mut().copy_mut(copy).expect("the copy exists");
            for velocity in copy.velocities_mut().iter_mut() {
                *velocity = (random.uniform::<T>() - T::HALF) * T::from_f64(2.0 * motion.spread);
            }
            for control in copy.controls_mut().iter_mut() {
                *control = T::from_f64(motion.lift * 1.2 * 9.81 / 4.0);
            }
        }
        simulation.settle_rotors().expect("the states fit");
        let bits = 8 * size_of::<T>();
        let steps = if copies == 1 { STEPS_ALONE } else { STEPS_IN_BATCH };
        let steps = motion.length.unwrap_or(steps);
        let start = simulation.save();
        let mut setting = Self {
            name: format!("| {name} | {copies} | {bits} | {threads} |"),
            copies,
            steps,
            calls: 1,
            run: Box::new(move |calls| {
                // The bodies fall. After about a quarter of an hour they are so
                // fast that a tree in 32 bit fails from rounding.
                simulation.restore(&start).expect("the states fit");
                let clock = Instant::now();
                for call in 0..calls {
                    if call > 0 && motion.length.is_some() {
                        simulation.restore(&start).expect("the states fit");
                    }
                    simulation.step(black_box(steps)).expect("the states fit");
                    assert_eq!(simulation.failures().count(), 0);
                }
                clock.elapsed()
            }),
            times: Vec::new(),
        };
        // The first call wakes the threads and fills the caches.
        (setting.run)(1);
        let once = (setting.run)(1);
        setting.calls =
            u32::try_from(TARGET.as_nanos() / once.as_nanos().max(1)).unwrap_or(1).max(1);
        setting
    }

    fn run_round(&mut self) {
        let time = (self.run)(self.calls).as_secs_f64() * 1e9;
        let steps = u32::try_from(self.steps * self.copies).expect("few steps in a call");
        self.times.push(time / f64::from(steps) / f64::from(self.calls));
    }

    fn print(&mut self) {
        self.times.sort_by(f64::total_cmp);
        let at = |quarter: usize| self.times[(self.times.len() - 1) * quarter / 4];
        let [least, lower, median, upper] = [at(0), at(1), at(2), at(3)];
        let millions = 1e3 / median;
        let name = &self.name;
        let digits = if millions < 0.1 { 3 } else { 1 };
        println!(
            "{name} {median:.0} | {lower:.0} to {upper:.0} | {least:.0} | {millions:.digits$} |"
        );
    }
}

fn add<T: Real>(settings: &mut Vec<Setting>, cores: usize, words: &[String]) {
    let (euler, runge_kutta) = (Integrator::Euler, Integrator::RungeKutta4);
    // So deep that no copy lands during the measurement. How far away it is changes
    // nothing: the first quick test finds it out.
    let floor = Some(1e5);
    for (name, model, motion) in [
        ("free body", model::<T>(0), FLIGHT),
        ("tree of 10", model(3), FLIGHT),
        ("quadrotor, Euler", quadrotor(euler, None), FLIGHT),
        ("quadrotor, Runge-Kutta 4", quadrotor(runge_kutta, None), FLIGHT),
        ("quadrotor and floor, Euler", quadrotor(euler, floor), FLIGHT),
        ("quadrotor and floor, Runge-Kutta 4", quadrotor(runge_kutta, floor), FLIGHT),
        ("quadrotor and exact IMU, Euler", quadrotor_with_sensors(euler, false), FLIGHT),
        ("quadrotor and noisy IMU, Euler", quadrotor_with_sensors(euler, true), FLIGHT),
        ("contact, a landing", quadrotor(euler, Some(0.1)), LANDING),
        ("contact, six boxes in a pile", pile(), PILE),
    ] {
        if !words.is_empty() && !words.iter().any(|word| name.contains(word)) {
            continue;
        }
        settings.push(Setting::new(name, &model, motion, 1, 1));
        // Long enough, so that they need no larger batches.
        let batches = if motion.length.is_some() { &[64][..] } else { &[64, 1024, 16384] };
        for &copies in batches {
            for threads in [1, cores] {
                settings.push(Setting::new(name, &model, motion, copies, threads));
            }
        }
    }
}

fn main() {
    let cores = available_parallelism().map_or(1, usize::from);
    // Cargo adds an option of its own.
    let words: Vec<_> = env::args().skip(1).filter(|word| !word.starts_with('-')).collect();
    let mut settings = Vec::new();
    add::<f64>(&mut settings, cores, &words);
    add::<f32>(&mut settings, cores, &words);
    for _ in 0..ROUNDS {
        for setting in &mut settings {
            setting.run_round();
        }
    }
    println!(
        "| Model | Copies | Bits | Threads | Median ns | Middle half | Least | Million steps/s |"
    );
    println!("|---|---|---|---|---|---|---|---|");
    for setting in &mut settings {
        setting.print();
    }
}
