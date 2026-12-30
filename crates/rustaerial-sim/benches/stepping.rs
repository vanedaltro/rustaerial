//! How long a step takes. `docs/benchmarks.md` has results and explains them.
//!
//! ```sh
//! cargo bench -p rustaerial-sim --bench stepping
//! ```
//!
//! Prints a Markdown table. Another program that runs at the same time slows
//! some measurements down. So all settings take turns, round after round, and
//! the table shows how much the rounds differ.

use std::hint::black_box;
use std::sync::Arc;
use std::thread::available_parallelism;
use std::time::{Duration, Instant};

use rustaerial_math::{Random, Real, Vec3};
use rustaerial_model::{
    BodyHandle, BodySpec, JointKind, JointSpec, MassProperties, Model, ModelBuilder,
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
    fn new<T: Real>(name: &str, model: &Arc<Model<T>>, copies: usize, threads: usize) -> Self {
        let mut simulation = Simulation::new(Arc::clone(model), copies)
            .and_then(|simulation| simulation.with_threads(threads))
            .expect("there is enough memory");
        let mut random = Random::new(1, 0, 0, 0);
        for copy in 0..copies {
            let mut copy = simulation.states_mut().copy_mut(copy).expect("the copy exists");
            for velocity in copy.velocities_mut().iter_mut() {
                *velocity = random.uniform::<T>() - T::HALF;
            }
        }
        let bits = 8 * size_of::<T>();
        let steps = if copies == 1 { STEPS_ALONE } else { STEPS_IN_BATCH };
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
                for _ in 0..calls {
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
        println!("{name} {median:.0} | {lower:.0} to {upper:.0} | {least:.0} | {millions:.1} |");
    }
}

fn add<T: Real>(settings: &mut Vec<Setting>, cores: usize) {
    for (name, arms) in [("free body", 0), ("tree of 10", 3)] {
        let model = model::<T>(arms);
        settings.push(Setting::new(name, &model, 1, 1));
        for copies in [64, 1024, 16384] {
            for threads in [1, cores] {
                settings.push(Setting::new(name, &model, copies, threads));
            }
        }
    }
}

fn main() {
    let cores = available_parallelism().map_or(1, usize::from);
    let mut settings = Vec::new();
    add::<f64>(&mut settings, cores);
    add::<f32>(&mut settings, cores);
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
