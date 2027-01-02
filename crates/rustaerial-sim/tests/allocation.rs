//! Counts the memory that stepping allocates.

// A global allocator needs unsafe code; this one only counts and passes on.
#![allow(unsafe_code)]

mod common;
#[path = "common/ropes.rs"]
mod ropes;
#[path = "common/servos.rs"]
mod servos;
#[path = "common/air.rs"]
mod walk;
#[path = "common/wind.rs"]
mod wind;

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use common::{
    INTEGRATORS, aircraft, carrier, controlled, drone, drone_in_room, gusts, pile, scatter,
    tricycle,
};
use rustaerial_dynamics::{Workspace, forward, step_accelerations};
use rustaerial_math::{Random, Vec3};
use rustaerial_model::air::{GustAxes, GustSpec, TurbulenceSpec};
use rustaerial_model::{
    BodyHandle, BodySpec, ContactMode, Integrator, JointKind, JointSpec, MassProperties, Model,
    ModelBuilder, Stages, State,
};
use rustaerial_sim::Simulation;

struct Counter;

static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

// SAFETY: every call goes to the system allocator unchanged. `realloc` uses
// these two.
unsafe impl GlobalAlloc for Counter {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        // SAFETY: the caller keeps the rules of `alloc`.
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        // SAFETY: the caller keeps the rules of `dealloc`.
        unsafe { System.dealloc(pointer, layout) }
    }
}

#[global_allocator]
static COUNTER: Counter = Counter;

/// How often memory is allocated while `work` runs.
fn count(work: impl FnOnce()) -> usize {
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    work();
    ALLOCATIONS.load(Ordering::Relaxed) - before
}

/// The count for 10,000 steps after the first. Each step has its own call, which
/// is the hardest case for the threads.
fn count_steps(mut simulation: Simulation<f64>) -> usize {
    simulation.step(1).unwrap();
    let count = count(|| {
        for _ in 0..10_000 {
            simulation.step(1).unwrap();
        }
    });
    assert_eq!(simulation.failures().count(), 0);
    count
}

fn drones(integrator: Integrator, copies: usize, threads: usize) -> Simulation<f64> {
    let model = drone(integrator);
    let simulation = Simulation::new(Arc::clone(&model), copies).unwrap();
    let mut simulation = simulation.with_threads(threads).unwrap().with_stages(gusts());
    scatter(&model, simulation.states_mut());
    simulation
}

/// This takes the shorter path.
fn free_body(integrator: Integrator) -> Arc<Model<f64>> {
    let mut builder = ModelBuilder::new();
    builder.options.integrator = integrator;
    let mass =
        MassProperties { mass: 1.0, principal: Vec3::splat(0.01), ..MassProperties::default() };
    let joints = vec![JointSpec { kind: JointKind::Free, ..JointSpec::default() }];
    builder.add_body(BodyHandle::WORLD, BodySpec { mass, joints, ..BodySpec::default() });
    Arc::new(builder.build().unwrap())
}

/// The only test in this program, because the counter counts for all threads.
#[test]
fn ten_thousand_steps_allocate_nothing() {
    for integrator in INTEGRATORS {
        assert_eq!(count_steps(drones(integrator, 2, 1)), 0, "{integrator:?}");
        let model = free_body(integrator);
        let simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        assert_eq!(count_steps(simulation), 0, "free body, {integrator:?}");

        // A load that is attached and released again and again.
        let mut simulation = Simulation::new(carrier::<f64>(integrator), 2).unwrap();
        simulation.step(1).unwrap();
        let allocated = count(|| {
            for step in 0..200 {
                let mut copy = simulation.states_mut().copy_mut(step % 2).unwrap();
                copy.set_equality(0, step % 5 < 3).unwrap();
                simulation.step(1).unwrap();
            }
        });
        assert_eq!(allocated, 0, "with an equality, {integrator:?}");
        // The same load, taken where it is then.
        let allocated = count(|| {
            for step in 0..200 {
                simulation.attach(step % 2, 0).unwrap();
                simulation.step(1).unwrap();
            }
        });
        assert_eq!(allocated, 0, "attached where it is, {integrator:?}");

        // Controllers, motors, servos for attitudes and suction.
        let model = servos::servos::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        simulation.states_mut().store(0, &servos::moving(&model, 0.0)).unwrap();
        assert_eq!(count_steps(simulation), 0, "with servos, {integrator:?}");

        // Every kind of tendon.
        let model = ropes::ropes::<f64>(integrator);
        let mut simulation = Simulation::new(Arc::clone(&model), 1).unwrap();
        simulation.states_mut().store(0, &ropes::swinging(&model, 0.0)).unwrap();
        assert_eq!(count_steps(simulation), 0, "with tendons, {integrator:?}");

        // What copies keep of the air, and wind that depends on the height.
        let simulation = Simulation::new(walk::model::<f64>(integrator), 2).unwrap();
        let simulation = simulation.with_stages(walk::stages());
        assert_eq!(count_steps(simulation), 0, "with changing air, {integrator:?}");
        let simulation = Simulation::new(walk::stormy::<f64>(integrator), 2).unwrap();
        assert_eq!(count_steps(simulation), 0, "in a storm, {integrator:?}");

        let own = TurbulenceSpec { wind_speed: 5.0, ..TurbulenceSpec::default() };
        let gust = GustSpec { axes: GustAxes::Flow, ..GustSpec::default() };
        let windy = wind::drone_in::<f64>(integrator, Some(own), vec![gust]);
        let simulation = Simulation::new(windy, 2).unwrap();
        assert_eq!(count_steps(simulation), 0, "in turbulence, {integrator:?}");

        let simulation = Simulation::new(aircraft(integrator), 2).unwrap();
        assert_eq!(count_steps(simulation), 0, "aircraft, {integrator:?}");
        let simulation = Simulation::new(controlled(integrator), 2).unwrap();
        assert_eq!(count_steps(simulation), 0, "with a control system, {integrator:?}");
        let simulation = Simulation::new(tricycle(integrator, 90.0), 2).unwrap();
        assert_eq!(count_steps(simulation), 0, "on wheels, {integrator:?}");

        for mode in [ContactMode::Detect, ContactMode::Solve] {
            let model = drone_in_room::<f64>(integrator, mode);
            let mut simulation = Simulation::new(Arc::clone(&model), 2).unwrap();
            scatter(&model, simulation.states_mut());
            // The solver takes most of the time of this test.
            simulation.step(1).unwrap();
            let count = count(|| simulation.step(300).unwrap());
            assert_eq!(count, 0, "with contacts, {integrator:?}, {mode:?}");
            let record = simulation.states().copy(0).unwrap().record().unwrap();
            assert!(record.first_touch.is_some());
        }

        // The parts of a step, which can be used alone.
        for model in [model, drone(integrator)] {
            let (stages, state) = (Stages::new(), State::new(&model));
            let mut workspace = Workspace::new(&model);
            let count = count(|| {
                forward(&model, &stages, &state, &mut workspace).unwrap();
                step_accelerations(&model, &stages, &state, &mut workspace).unwrap();
            });
            assert_eq!(count, 0, "{integrator:?}");
        }
    }
    let model = pile::<f64>(ContactMode::Detect);
    let (mut state, mut workspace) = (State::new(&model), Workspace::new(&model));
    let mut touching = vec![false; model.shape_pairs().len()];
    let count = count(|| {
        for number in 0..200 {
            let mut random = Random::new(1, 0, number, 0);
            for place in state.positions.as_chunks_mut::<7>().0 {
                for value in place.iter_mut() {
                    *value = random.uniform::<f64>() - 0.5;
                }
                place[2] *= 0.5;
                let length = place[3..].iter().map(|value| value * value).sum::<f64>().sqrt();
                place[3..].iter_mut().for_each(|value| *value /= length);
            }
            forward(&model, &Stages::new(), &state, &mut workspace).unwrap();
            for contact in workspace.contacts() {
                touching[contact.pair] = true;
            }
        }
    });
    assert_eq!(count, 0, "all forms");
    assert!(touching.iter().all(|&touches| touches));

    // Last, because threads that end allocate as well.
    //
    // A thread needs a lock and a signal when it waits for the first time, and
    // a place in the list of threads when it looks for work for the first time.
    // On macOS that is 3 small allocations, and it can happen long after the
    // first step if the machine is busy. The channels to the lead need some too.
    // Nothing of this grows with the number of steps.
    let threads = 8;
    // Blocks of 8 copies: three threads get work in each call.
    let count = count_steps(drones(Integrator::ImplicitFast, 20, threads));
    println!("{threads} threads: {count}");
    assert!(count <= 4 * threads, "{count}");
}
