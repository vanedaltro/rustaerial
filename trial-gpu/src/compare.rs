//! Differences between the GPU and the CPU in 32 and 64 bit.
//!
//! What is expected comes from the CPU only. The difference between its two number types tells
//! how much of a difference is just rounding.

use std::sync::Arc;

use rustaerial::Simulation;
use rustaerial::math::Real;
use rustaerial::model::{BatchState, Integrator, Model, ModelBuilder, State};
use serde_json::{Value, json};

use crate::Fault;
use crate::batch::{Compiled, GpuBatch, Rhythm, Tuning};
use crate::gpu::Gpu;
use crate::models::{self, FLIGHT, Spread, WILD};
use crate::quadrotor;

/// The limit of the design for positions after 1 s, in metres.
pub const LIMIT: f64 = 1e-4;

/// Quantities that are compared, with their units.
const NAMES: [&str; 7] = [
    "position m",
    "attitude rad",
    "velocity m/s",
    "rate rad/s",
    "rotor speed rad/s",
    "voltage V",
    "charge C",
];

/// The largest difference of each kind in [`NAMES`] for one copy.
fn differences<A: Real, B: Real>(a: &State<A>, b: &State<B>) -> [f64; 7] {
    let far = |a: &[A], b: &[B]| {
        a.iter().zip(b).map(|(a, b)| (a.to_f64() - b.to_f64()).powi(2)).sum::<f64>().sqrt()
    };
    let most = |pairs: &mut dyn Iterator<Item = f64>| pairs.map(f64::abs).fold(0.0, f64::max);
    // q and -q are the same attitude. For small angles the distance is half of the angle.
    let turn = {
        let minus: Vec<A> = a.positions[3..7].iter().map(|v| -*v).collect();
        2.0 * far(&a.positions[3..7], &b.positions[3..7]).min(far(&minus, &b.positions[3..7]))
    };
    let rotors = a.rotors.iter().zip(&b.rotors);
    let batteries = || a.batteries.iter().zip(&b.batteries);
    [
        far(&a.positions[..3], &b.positions[..3]),
        turn,
        far(&a.velocities[..3], &b.velocities[..3]),
        far(&a.velocities[3..6], &b.velocities[3..6]),
        most(&mut rotors.map(|(a, b)| a.speed.to_f64() - b.speed.to_f64())),
        most(&mut batteries().map(|(a, b)| a.voltage.to_f64() - b.voltage.to_f64())),
        most(&mut batteries().map(|(a, b)| a.charge_used.to_f64() - b.charge_used.to_f64())),
    ]
}

/// Statistics of one kind of difference over all copies.
pub fn summary(mut values: Vec<f64>) -> Value {
    values.sort_by(f64::total_cmp);
    let at = |part: f64| values[((values.len() - 1) as f64 * part) as usize];
    json!({ "median": at(0.5), "p99": at(0.99), "max": at(1.0) })
}

/// The copies on the CPU, with the starts of the trial and rotors that already turn.
pub fn simulation<T: Real>(
    model: &Arc<Model<T>>,
    copies: usize,
    threads: usize,
    spread: Spread,
) -> Result<Simulation<T>, Fault> {
    let mut simulation = Simulation::new(Arc::clone(model), copies)?.with_threads(threads)?;
    for copy in 0..copies {
        let state = models::start(model, copy as u32, spread);
        simulation.states_mut().store(copy, &state)?;
    }
    simulation.settle_rotors()?;
    Ok(simulation)
}

/// Moves every velocity, and the masses, rotors and batteries of each copy, by the smallest step
/// that 32 bit has. How far the CPU then ends from itself shows how much a flight reacts to a tiny
/// change. It is not a measure of all rounding, because a processor also rounds in every step.
pub fn nudge(model: &Model<f32>, states: &mut BatchState<f32>) -> Result<(), Fault> {
    let mut state = State::new(model);
    for copy in 0..states.copies() {
        states.load(copy, &mut state)?;
        let variation = &mut state.variation;
        let rotors = variation.rotors.iter_mut().flat_map(|rotor| {
            [&mut rotor.thrust, &mut rotor.torque, &mut rotor.speed_constant, &mut rotor.resistance]
        });
        let batteries = variation
            .batteries
            .iter_mut()
            .flat_map(|battery| [&mut battery.voltage, &mut battery.resistance]);
        let masses = state.masses.iter_mut().skip(1).map(|mass| &mut mass.mass);
        for value in state.velocities.iter_mut().chain(masses).chain(rotors).chain(batteries) {
            *value = value.next_up();
        }
        states.store(copy, &state)?;
    }
    Ok(())
}

/// Gives a copy these control values.
pub fn give_controls<T: Real>(
    states: &mut BatchState<T>,
    copy: usize,
    controls: &[f32],
) -> Result<(), Fault> {
    let mut view = states.copy_mut(copy).ok_or("no such copy")?;
    for (to, value) in view.controls_mut().iter_mut().zip(controls) {
        *to = T::from_f64(f64::from(*value));
    }
    Ok(())
}

/// The same states in blocks of another width.
pub fn rearranged(
    model: &Model<f32>,
    states: &BatchState<f32>,
    width: usize,
) -> Result<BatchState<f32>, Fault> {
    let mut other = BatchState::with_width(model, states.copies(), width)?;
    let mut state = State::new(model);
    for copy in 0..states.copies() {
        states.load(copy, &mut state)?;
        other.store(copy, &state)?;
    }
    Ok(other)
}

/// Flies the same starts on the GPU and on the CPU in both number types.
///
/// Every `steps_per_decision` steps all copies get new controls, as from a policy.
pub fn flights(
    gpu: &Gpu,
    builder: &ModelBuilder,
    tuning: Tuning,
    copies: usize,
    steps: u32,
    steps_per_decision: u32,
    spread: Spread,
) -> Result<Value, Fault> {
    let (small, large) = (Arc::new(builder.build::<f32>()?), Arc::new(builder.build::<f64>()?));
    let threads = std::thread::available_parallelism()?.get();
    let mut cpu = simulation(&small, copies, threads, spread)?;
    let mut exact = simulation(&large, copies, threads, spread)?;
    // Both start from the same numbers, those in 32 bit: the start is not what is compared.
    let (mut state, mut wide) = (State::new(&small), State::new(&large));
    for copy in 0..copies {
        cpu.states().load(copy, &mut state)?;
        exact.states().load(copy, &mut wide)?;
        widen(&state, &mut wide);
        exact.states_mut().store(copy, &wide)?;
    }
    let mut nudged = simulation(&small, copies, threads, spread)?;
    nudge(&small, nudged.states_mut())?;
    let compiled = Compiled::new(gpu, quadrotor::kernel(&small, tuning)?)?;
    let batch = GpuBatch::new(gpu, &compiled, copies)?;
    let width = compiled.kernel.layout.batch_width(copies);
    let mut states = rearranged(&small, cpu.states(), width)?;
    let mut decision = 0;
    let mut left = steps;
    let mut failures = 0;
    while left > 0 {
        let now = left.min(steps_per_decision);
        batch.upload(&states)?;
        batch.step(now, Rhythm::default())?;
        let (_, failed) = batch.download(&mut states, small.options().timestep.to_f64())?;
        failures = failures.max(failed.len());
        cpu.step(now as usize)?;
        nudged.step(now as usize)?;
        exact.step(now as usize)?;
        left -= now;
        decision += 1;
        if left > 0 {
            for copy in 0..copies {
                let number = copy as u32;
                states.load(copy, &mut state)?;
                models::set_controls(&small, &mut state, number, decision, spread);
                states.store(copy, &state)?;
                give_controls(cpu.states_mut(), copy, &state.controls)?;
                give_controls(nudged.states_mut(), copy, &state.controls)?;
                give_controls(exact.states_mut(), copy, &state.controls)?;
            }
        }
    }
    let (mut other, mut third) = (State::new(&small), State::new(&small));
    let mut kinds: [[Vec<f64>; 4]; 7] = Default::default();
    for copy in 0..copies {
        states.load(copy, &mut state)?;
        cpu.states().load(copy, &mut other)?;
        nudged.states().load(copy, &mut third)?;
        exact.states().load(copy, &mut wide)?;
        if state.steps != other.steps {
            return Err(format!("copy {copy} made another number of steps").into());
        }
        let found = [
            differences(&state, &other),
            differences(&state, &wide),
            differences(&other, &wide),
            differences(&other, &third),
        ];
        for (pair, found) in found.into_iter().enumerate() {
            for (kind, value) in found.into_iter().enumerate() {
                kinds[kind][pair].push(value);
            }
        }
    }
    let within = kinds[0][0].iter().filter(|far| **far <= LIMIT).count();
    let limit = kinds[0][0].iter().copied().fold(0.0, f64::max);
    let mut table = serde_json::Map::new();
    for (name, [to_32, to_64, between, itself]) in NAMES.into_iter().zip(kinds) {
        table.insert(
            name.into(),
            json!({
                "gpu_to_cpu32": summary(to_32),
                "gpu_to_cpu64": summary(to_64),
                "cpu32_to_cpu64": summary(between),
                "cpu32_to_itself_nudged": summary(itself),
            }),
        );
    }
    Ok(json!({
        "copies": copies,
        "steps": steps,
        "steps_per_decision": steps_per_decision,
        "failures_gpu": failures,
        "failures_cpu32": cpu.failures().count(),
        "failures_cpu64": exact.failures().count(),
        "max_position_difference_m": limit,
        "within_1e-4_m": limit <= LIMIT,
        "copies_within_1e-4_m": within,
        "differences": table,
    }))
}

/// Writes all numbers of a state in 32 bit into one in 64 bit.
pub fn widen(from: &State<f32>, to: &mut State<f64>) {
    let copy = |from: &[f32], to: &mut [f64]| {
        for (to, from) in to.iter_mut().zip(from) {
            *to = f64::from(*from);
        }
    };
    copy(&from.positions, &mut to.positions);
    copy(&from.velocities, &mut to.velocities);
    copy(&from.controls, &mut to.controls);
    for (to, from) in to.masses.iter_mut().zip(&from.masses) {
        *to = from.cast();
    }
    for (to, from) in to.rotors.iter_mut().zip(&from.rotors) {
        to.speed = from.speed.into();
        to.effectiveness = from.effectiveness.into();
    }
    for (to, from) in to.batteries.iter_mut().zip(&from.batteries) {
        to.charge_used = from.charge_used.into();
        to.charge_carry = from.charge_carry.into();
        to.voltage = from.voltage.into();
        to.current = from.current.into();
    }
    let (from, to) = (&from.variation, &mut to.variation);
    to.wind = from.wind.cast();
    to.density = from.density.into();
    for (to, from) in to.rotors.iter_mut().zip(&from.rotors) {
        to.thrust = from.thrust.into();
        to.torque = from.torque.into();
        to.speed_constant = from.speed_constant.into();
        to.resistance = from.resistance.into();
    }
    for (to, from) in to.batteries.iter_mut().zip(&from.batteries) {
        to.voltage = from.voltage.into();
        to.capacity = from.capacity.into();
        to.resistance = from.resistance.into();
    }
    copy(&from.drags, &mut to.drags);
}

/// Every part of the quadcopter for one step, then whole flights of 1 s, with both integrators.
pub fn quadrotor(gpu: &Gpu, copies: usize) -> Result<Value, Fault> {
    let mut results = serde_json::Map::new();
    for integrator in [Integrator::Euler, Integrator::ImplicitFast] {
        let tuning = Tuning::default();
        let mut parts = serde_json::Map::new();
        for (name, builder) in models::parts(integrator)? {
            let step = flights(gpu, &builder, tuning, copies, 1, 1, WILD)?;
            let flight = flights(gpu, &builder, tuning, copies, 500, 10, FLIGHT)?;
            let wild = flights(gpu, &builder, tuning, copies, 500, 10, WILD)?;
            parts.insert(
                name.into(),
                json!({ "one step": step, "flight of 1 s": flight, "wild flight of 1 s": wild }),
            );
        }
        results.insert(format!("{integrator:?}"), parts.into());
    }
    // If these agree much better with 64 bit than the CPU in 32 bit does, then the search for the
    // voltage is what limits the accuracy of 32 bit, and not the shader.
    let tuning = Tuning { close_voltage: true, ..Tuning::default() };
    let mut parts = serde_json::Map::new();
    for (name, builder) in models::parts(Integrator::Euler)? {
        if name.starts_with("motors") {
            let flight = flights(gpu, &builder, tuning, copies, 500, 10, FLIGHT)?;
            let wild = flights(gpu, &builder, tuning, copies, 500, 10, WILD)?;
            let both = json!({ "flight of 1 s": flight, "wild flight of 1 s": wild });
            parts.insert(name.into(), both);
        }
    }
    results.insert("Euler, voltage searched closer".into(), parts.into());
    Ok(results.into())
}
