//! Counts the memory that stepping allocates.

// A global allocator needs unsafe code; this one only counts and passes on.
#![allow(unsafe_code)]

mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use common::{INTEGRATORS, drone, gusts, scatter};
use rustaerial_dynamics::{Workspace, forward, step_accelerations};
use rustaerial_math::Vec3;
use rustaerial_model::{
    BodyHandle, BodySpec, Integrator, JointKind, JointSpec, MassProperties, Model, ModelBuilder,
    Stages, State,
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
