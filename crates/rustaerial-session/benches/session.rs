//! From how much work on threads are faster than one, and what a session costs.
//! `docs/benchmarks.md` has results.
//!
//! ```sh
//! cargo bench -p rustaerial-session --bench session
//! ```
//!
//! Other programs disturb some measurements. So all settings take turns, and the
//! table has the median of the rounds.

use std::sync::Arc;
use std::time::{Duration, Instant};

use rustaerial::Simulation;
use rustaerial_session::{Change, Length, LoadRequest, Session, Speed};

const ROUNDS: usize = 15;
/// How long one measurement takes.
const TARGET: Duration = Duration::from_millis(10);

const FREE_BODY: &str = r#"<mujoco><worldbody><body><freejoint/>
<geom size="0.1" mass="1"/></body></worldbody></mujoco>"#;

fn quadrotor(copies: usize) -> LoadRequest {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
    LoadRequest {
        copies,
        changes: vec![Change::new("actuator/*/control", 1.2 * 9.81 / 4.0)],
        settle_rotors: true,
        ..LoadRequest::file(path)
    }
}

fn session(request: &LoadRequest) -> Session {
    Session::load(request).expect("the model is valid")
}

/// The median time of a call in nanoseconds, for each of these functions.
fn measure(calls: &mut [Box<dyn FnMut() + '_>]) -> Vec<f64> {
    let mut times = vec![Vec::new(); calls.len()];
    for _ in 0..ROUNDS {
        for (call, times) in calls.iter_mut().zip(&mut times) {
            let (started, mut count) = (Instant::now(), 0_u32);
            while started.elapsed() < TARGET {
                call();
                count += 1;
            }
            times.push(started.elapsed().as_secs_f64() * 1e9 / f64::from(count));
        }
    }
    let median = |mut times: Vec<f64>| {
        times.sort_by(f64::total_cmp);
        times[times.len() / 2]
    };
    times.into_iter().map(median).collect()
}

/// Calls of the engine as a recording makes them: a few steps each, one after the
/// other.
fn threads(name: &str, request: &dyn Fn(usize) -> LoadRequest) {
    for (copies, steps) in
        [(16, 1), (64, 1), (256, 1), (1024, 1), (16, 20), (64, 5), (64, 20), (16, 200)]
    {
        let all = std::thread::available_parallelism().map_or(1, usize::from);
        let counts = [1, all.min(copies / 8)];
        let mut simulations = counts.map(|threads| {
            let session = session(&request(copies));
            let simulation = Simulation::new(Arc::clone(session.model()), copies);
            let mut simulation = simulation
                .and_then(|simulation| simulation.with_threads(threads))
                .expect("there is enough memory");
            simulation.states_mut().clone_from(session.states());
            simulation
        });
        let mut calls: Vec<Box<dyn FnMut()>> = Vec::new();
        for simulation in &mut simulations {
            calls.push(Box::new(|| simulation.step(steps).expect("the states fit")));
        }
        let times = measure(&mut calls);
        println!(
            "| {name} | {copies} | {steps} | {:.0} | {:.0} | {} | {:.2} |",
            times[0] / 1000.0,
            times[1] / 1000.0,
            counts[1],
            times[0] / times[1],
        );
    }
}

/// The same long run by the engine alone and by a session.
fn overhead() {
    const STEPS: u32 = 2000;
    let request = LoadRequest { threads: Some(1), ..quadrotor(1) };
    let mut session = session(&request);
    let mut simulation =
        Simulation::new(Arc::clone(session.model()), 1).expect("there is enough memory");
    simulation.states_mut().clone_from(session.states());
    let times = measure(&mut [
        Box::new(|| simulation.step(STEPS as usize).expect("the states fit")),
        Box::new(|| {
            let run = session.run(Length::Steps(STEPS.into()), Speed::Fast);
            run.expect("the run is valid");
        }),
    ]);
    let [engine, session] = [times[0], times[1]].map(|time| time / f64::from(STEPS));
    println!(
        "\nOne copy, {STEPS} steps: {engine:.1} ns per step alone, {session:.1} ns in a session"
    );
}

fn main() {
    println!("| Model | Copies | Steps per call | One thread us | Threads us | Threads | Gain |");
    println!("|---|---|---|---|---|---|---|");
    threads("quadrotor", &quadrotor);
    threads("free body", &|copies| LoadRequest { copies, ..LoadRequest::text(FREE_BODY) });
    overhead();
}
