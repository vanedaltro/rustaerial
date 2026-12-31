//! Measurements of time: compilation, transfer and steps on the GPU, and the CPU beside them.

use std::sync::Arc;
use std::time::{Instant, SystemTime};

use rustaerial::Simulation;
use rustaerial::math::Real;
use rustaerial::model::{Integrator, Model, ModelBuilder};
use serde_json::{Value, json};

use crate::Fault;
use crate::batch::{Compiled, GpuBatch, Guards, Kernel, Rhythm, Tuning};
use crate::compare::{rearranged, simulation};
use crate::gpu::Gpu;
use crate::machine;
use crate::models::FLIGHT;
use crate::tree_check;

/// Repeated measurements of the same thing.
#[derive(Clone, Debug, Default)]
pub struct Times(Vec<f64>);

impl Times {
    pub fn add(&mut self, time: f64) {
        self.0.push(time);
    }

    fn at(&self, part: f64) -> f64 {
        let mut sorted = self.0.clone();
        sorted.sort_by(f64::total_cmp);
        let last = sorted.len().saturating_sub(1);
        sorted.get((last as f64 * part).round() as usize).copied().unwrap_or(f64::NAN)
    }

    pub fn median(&self) -> f64 {
        self.at(0.5)
    }

    pub fn least(&self) -> f64 {
        self.at(0.0)
    }

    pub fn json(&self) -> Value {
        json!({
            "median": self.median(),
            "quarter": self.at(0.25),
            "three_quarters": self.at(0.75),
            "least": self.least(),
            "rounds": self.0.len(),
        })
    }
}

/// Turns a model into a kernel.
pub type MakeKernel = fn(&Model<f32>, Tuning) -> Result<Kernel, String>;

/// How long it takes to compile a kernel: for the first time, and again when the driver has it.
pub fn compilation(gpu: &Gpu, model: &Model<f32>, make: MakeKernel) -> Result<Value, Fault> {
    let (mut first, mut again) = (Times::default(), Times::default());
    let now = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH)?.as_nanos() as u64;
    for round in 0..5 {
        let nonce = Some(now + round);
        for times in [&mut first, &mut again] {
            let kernel = make(model, Tuning::default())?;
            times.add(Compiled::with_nonce(gpu, kernel, nonce)?.time.as_secs_f64() * 1e3);
        }
    }
    Ok(json!({ "first_ms": first.json(), "again_ms": again.json() }))
}

/// One number of copies, on the GPU and on the CPU.
struct Pair<'a> {
    copies: usize,
    steps: u32,
    batch: GpuBatch<'a>,
    start: rustaerial::model::BatchState<f32>,
    end: rustaerial::model::BatchState<f32>,
    cpu: Simulation<f32>,
    cpu_start: rustaerial::sim::Snapshot<f32>,
    /// The same copies with a single thread, for fewer steps: see `steps_alone`.
    alone: Simulation<f32>,
    steps_alone: u32,
    gpu_wall: Times,
    gpu_clock: Times,
    cpu_wall: Times,
    alone_wall: Times,
    upload: Times,
    download: Times,
}

/// Compares GPU and CPU for several numbers of copies.
///
/// Both make the same steps from the same start with the same controls. GPU and CPU take turns,
/// and so do the numbers of copies, so that another program does not disturb one line alone.
/// The CPU uses 32 bit and all threads, and once more a single one. [`cpu`] shows whether these are
/// its fastest settings.
pub fn against_cpu(
    gpu: &Gpu,
    builder: &ModelBuilder,
    make: MakeKernel,
    tuning: Tuning,
    rhythm: Rhythm,
    copies: &[usize],
    rounds: usize,
) -> Result<Value, Fault> {
    let model = Arc::new(builder.build::<f32>()?);
    let threads = std::thread::available_parallelism()?.get();
    let timestep = model.options().timestep.to_f64();
    let compiled = Compiled::new(gpu, make(&model, tuning)?)?;
    let mut pairs = Vec::new();
    for &copies in copies {
        let cpu = simulation(&model, copies, threads, FLIGHT)?;
        let width = compiled.kernel.layout.batch_width(copies);
        let start = rearranged(&model, cpu.states(), width)?;
        // Long enough for the clock, and no more than a second of flight: a drone whose controls
        // stay the same for longer tumbles and falls, which is another work.
        let steps = (2_000_000 / copies).clamp(100, 500) as u32;
        let cpu_start = cpu.save();
        let mut alone = simulation(&model, copies, 1, FLIGHT)?;
        alone.restore(&cpu_start)?;
        pairs.push(Pair {
            copies,
            steps,
            // One thread needs the same time for a copy however many there are, so the first steps
            // of many copies are enough. All of them would take minutes.
            steps_alone: (400_000 / copies as u32).clamp(10, steps),
            alone,
            batch: GpuBatch::new(gpu, &compiled, copies)?,
            end: start.clone(),
            start,
            cpu_start,
            cpu,
            gpu_wall: Times::default(),
            gpu_clock: Times::default(),
            cpu_wall: Times::default(),
            alone_wall: Times::default(),
            upload: Times::default(),
            download: Times::default(),
        });
    }
    // Round 0 warms up caches, threads and clocks, and is not counted.
    for round in 0..=rounds {
        for pair in &mut pairs {
            let steps = f64::from(pair.steps) * pair.copies as f64;
            // A GPU that was idle runs slowly at first. In a training it never is, so it makes the
            // same steps once before the clock starts. Threads of the CPU wake up within a call.
            pair.batch.upload(&pair.start)?;
            pair.batch.step(pair.steps, rhythm)?;
            let upload = pair.batch.upload(&pair.start)?;
            let time = pair.batch.step(pair.steps, rhythm)?;
            let (download, failures) = pair.batch.download(&mut pair.end, timestep)?;
            pair.end.clone_from(&pair.start);
            pair.cpu.step(10)?;
            pair.cpu.restore(&pair.cpu_start)?;
            let clock = Instant::now();
            pair.cpu.step(pair.steps as usize)?;
            let cpu = clock.elapsed();
            pair.alone.restore(&pair.cpu_start)?;
            let clock = Instant::now();
            pair.alone.step(pair.steps_alone as usize)?;
            let alone = clock.elapsed();
            if !failures.is_empty() || pair.cpu.failures().count() > 0 {
                return Err("a copy failed, so the times mean nothing".into());
            }
            if round == 0 {
                continue;
            }
            pair.gpu_wall.add(time.wall.as_secs_f64() * 1e9 / steps);
            if let Some(clock) = time.gpu {
                pair.gpu_clock.add(clock.as_secs_f64() * 1e9 / steps);
            }
            pair.cpu_wall.add(cpu.as_secs_f64() * 1e9 / steps);
            let steps = f64::from(pair.steps_alone) * pair.copies as f64;
            pair.alone_wall.add(alone.as_secs_f64() * 1e9 / steps);
            pair.upload.add(upload.as_secs_f64() * 1e6);
            pair.download.add(download.as_secs_f64() * 1e6);
        }
    }
    let rows: Vec<Value> = pairs
        .iter()
        .map(|pair| {
            json!({
                "copies": pair.copies,
                "steps": pair.steps,
                "gpu_ns_per_step": pair.gpu_wall.json(),
                "gpu_clock_ns_per_step": pair.gpu_clock.json(),
                "cpu_ns_per_step": pair.cpu_wall.json(),
                "cpu_one_thread_ns_per_step": pair.alone_wall.json(),
                "gpu_million_steps_per_s": 1e3 / pair.gpu_wall.median(),
                "cpu_million_steps_per_s": 1e3 / pair.cpu_wall.median(),
                "times_as_fast_median": pair.cpu_wall.median() / pair.gpu_wall.median(),
                "times_as_fast_least": pair.cpu_wall.least() / pair.gpu_wall.least(),
                "times_as_fast_as_one_thread_median":
                    pair.alone_wall.median() / pair.gpu_wall.median(),
                "upload_us": pair.upload.json(),
                "download_us": pair.download.json(),
            })
        })
        .collect();
    Ok(json!({
        "integrator": format!("{:?}", model.options().integrator),
        "cpu_threads": threads,
        "group": tuning.group,
        "width": tuning.width,
        "steps_per_dispatch": rhythm.steps_per_dispatch,
        "dispatches_per_submission": rhythm.dispatches_per_submission,
        "load_at_end": machine::load(),
        "rows": rows,
    }))
}

/// The CPU alone in both number types and with several numbers of threads, to find its fastest
/// settings. Needs no GPU, so it can be repeated with other settings of the compiler.
pub fn cpu(copies: usize, rounds: usize) -> Result<Value, Fault> {
    let all = std::thread::available_parallelism()?.get();
    // Many processors report two threads for each core, and the second gains little or nothing.
    let threads = if all >= 4 { vec![all, all / 2] } else { vec![all] };
    let quadrotor = crate::models::quadrotor(Integrator::Euler)?;
    let tree = crate::tree::drone_with_arms(Integrator::Euler)?;
    let mut quadrotors = Vec::new();
    let mut trees = Vec::new();
    for threads in threads {
        let small = simulation(&Arc::new(quadrotor.build::<f32>()?), copies, threads, FLIGHT)?;
        let large = simulation(&Arc::new(quadrotor.build::<f64>()?), copies, threads, FLIGHT)?;
        quadrotors.push((format!("32 bit, {threads} threads"), timer(small, 100)));
        quadrotors.push((format!("64 bit, {threads} threads"), timer(large, 100)));
        let spread = tree_check::FLIGHT;
        let small =
            tree_check::simulation(&Arc::new(tree.build::<f32>()?), copies, threads, spread)?;
        let large =
            tree_check::simulation(&Arc::new(tree.build::<f64>()?), copies, threads, spread)?;
        trees.push((format!("32 bit, {threads} threads"), timer(small, 25)));
        trees.push((format!("64 bit, {threads} threads"), timer(large, 25)));
    }
    Ok(json!({
        "copies": copies,
        "quadcopter": in_turns(quadrotors, rounds)?,
        "tree": in_turns(trees, rounds)?,
        "load_at_end": machine::load(),
    }))
}

/// Makes some steps and tells how many ns each of them took for a copy.
type Timer = Box<dyn FnMut() -> Result<f64, Fault>>;

/// The same steps from the same start at each call.
fn timer<T: Real>(mut simulation: Simulation<T>, steps: usize) -> Timer {
    let start = simulation.save();
    Box::new(move || {
        simulation.restore(&start)?;
        let clock = Instant::now();
        simulation.step(steps)?;
        let time = clock.elapsed().as_secs_f64() * 1e9;
        Ok(time / (steps * simulation.states().copies()) as f64)
    })
}

fn in_turns(mut settings: Vec<(String, Timer)>, rounds: usize) -> Result<Vec<Value>, Fault> {
    let mut times = vec![Times::default(); settings.len()];
    for round in 0..=rounds {
        for ((_, step), times) in settings.iter_mut().zip(&mut times) {
            let time = step()?;
            if round > 0 {
                times.add(time);
            }
        }
    }
    let rows = settings.iter().zip(&times);
    Ok(rows
        .map(|((name, _), times)| json!({ "setting": name, "ns_per_step": times.json() }))
        .collect())
}

/// Tries layouts, work groups and rhythms with one number of copies.
pub fn settings(
    gpu: &Gpu,
    builder: &ModelBuilder,
    make: MakeKernel,
    copies: usize,
    rounds: usize,
) -> Result<Value, Fault> {
    let model = Arc::new(builder.build::<f32>()?);
    let states = simulation(&model, copies, 1, FLIGHT)?;
    let (tuning, rhythm) = (Tuning::default(), Rhythm::default());
    let mut tried: Vec<(String, Tuning, Rhythm)> = Vec::new();
    for width in [None, Some(1), Some(8), Some(32), Some(64)] {
        let name = width.map_or("all".into(), |width| width.to_string());
        for steps in [1, 50] {
            let rhythm = Rhythm { steps_per_dispatch: steps, ..rhythm };
            let name = format!("copies in a block: {name}, {steps} steps per dispatch");
            tried.push((name, Tuning { width, ..tuning }, rhythm));
        }
    }
    for group in [16, 32, 64, 128, 256] {
        tried.push((format!("work group: {group}"), Tuning { group, ..tuning }, rhythm));
    }
    for steps in [1, 50] {
        let rhythm = Rhythm { steps_per_dispatch: steps, ..rhythm };
        let add = format!("{steps} steps per dispatch");
        tried.push((
            format!("model as constants, {add}"),
            Tuning { baked: true, ..tuning },
            rhythm,
        ));
        for (name, loops, indices) in [("all guards", true, true), ("no guards", false, false)] {
            let tuning = Tuning { guards: Guards { loops, indices }, ..tuning };
            tried.push((format!("{name}, {add}"), tuning, rhythm));
        }
    }
    for (steps_per_dispatch, dispatches_per_submission) in
        [(1, 1), (1, 10), (1, 200), (5, 1), (10, 1), (10, 20), (50, 1), (50, 4), (200, 1)]
    {
        let name = format!("{steps_per_dispatch} steps x {dispatches_per_submission} dispatches");
        tried.push((name, tuning, Rhythm { steps_per_dispatch, dispatches_per_submission }));
    }
    let mut kernels = Vec::new();
    for (_, tuning, _) in &tried {
        kernels.push(Compiled::new(gpu, make(&model, *tuning)?)?);
    }
    let mut batches = Vec::new();
    for kernel in &kernels {
        let width = kernel.kernel.layout.batch_width(copies);
        let start = rearranged(&model, states.states(), width)?;
        batches.push((GpuBatch::new(gpu, kernel, copies)?, start, Times::default()));
    }
    let steps = 200;
    for round in 0..=rounds {
        for ((batch, start, times), (_, _, rhythm)) in batches.iter_mut().zip(&tried) {
            batch.upload(start)?;
            let time = batch.step(steps, *rhythm)?;
            if round > 0 {
                times.add(time.wall.as_secs_f64() * 1e9 / (f64::from(steps) * copies as f64));
            }
        }
    }
    let rows: Vec<Value> = tried
        .iter()
        .zip(&batches)
        .map(|((name, ..), (_, _, times))| json!({ "setting": name, "ns_per_step": times.json() }))
        .collect();
    Ok(json!({ "copies": copies, "steps": steps, "rows": rows, "load_at_end": machine::load() }))
}

/// Everything about the speed of the quadcopter.
pub fn quadrotor(gpu: &Gpu, copies: &[usize], rounds: usize) -> Result<Value, Fault> {
    let make: MakeKernel = crate::quadrotor::kernel;
    let mut results = serde_json::Map::new();
    let euler = crate::models::quadrotor(Integrator::Euler)?;
    let implicit = crate::models::quadrotor(Integrator::ImplicitFast)?;
    let tables = crate::models::with_tables(euler.clone());
    let usual = Tuning::default();
    let guarded = Tuning { guards: Guards::ALL, ..usual };
    for (name, builder, tuning) in [
        ("euler", euler.clone(), usual),
        ("implicit", implicit, usual),
        ("euler, tables", tables, usual),
        ("euler, all guards of wgpu", euler, guarded),
    ] {
        let compile = compilation(gpu, &builder.build()?, make)?;
        let rhythm = Rhythm::default();
        let steps = against_cpu(gpu, &builder, make, tuning, rhythm, copies, rounds)?;
        results.insert(name.into(), json!({ "compilation": compile, "against_cpu": steps }));
    }
    Ok(results.into())
}
