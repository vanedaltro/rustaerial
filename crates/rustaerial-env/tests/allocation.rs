//! Counts the memory that stepping environments allocates.

// A global allocator needs unsafe code; this one only counts and passes on.
#![allow(unsafe_code)]

mod common;

use std::alloc::{GlobalAlloc, Layout, System};
use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use common::{EXAMPLES, act, batch, full, options, short_hover};
use rustaerial_env::{ResetMode, Task, TermSpec, Value};
use rustaerial_format::Loader;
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

/// The only test in this program, because the counter counts for all threads.
#[test]
fn steps_and_resets_allocate_nothing() {
    // The threads of a batch that is dropped end a little later, and allocate as they do. So
    // none is dropped while another is counted, and one thread comes before there are more.
    let mut kept = Vec::new();
    for (threads, task) in [(1, short_hover()), (1, full()), (4, short_hover()), (4, full())] {
        let options = options(40, threads, ResetMode::SameStep);
        let mut batch = batch::<f32>(&task, &options).unwrap();
        batch.step().unwrap();
        let before = ALLOCATIONS.load(Ordering::Relaxed);
        for call in 0..2000 {
            act(&mut batch, call);
            batch.step().unwrap();
        }
        batch.reset(Some(1)).unwrap();
        let count = ALLOCATIONS.load(Ordering::Relaxed) - before;
        assert!(batch.seeds().iter().all(|seed| *seed == 1));
        println!("{threads} threads: {count}");
        // Each thread needs a few small pieces when it first looks for work or waits, which
        // can happen late. `rustaerial-sim` has the same limit and explains it.
        let most = if threads == 1 { 0 } else { 4 * threads };
        assert!(count <= most, "{count} with {threads} threads");
        kept.push(batch);
    }
    // Episodes that begin in steady flights, which were all found before the first one.
    let numbers = BTreeMap::from([("speed".to_owned(), Value::from([0.0, 4.0]))]);
    let trim = TermSpec::new("start_trim").with("numbers", Value::Table(numbers));
    let task = Task { random: vec![trim], ..short_hover() };
    let mut steady = batch::<f32>(&task, &options(40, 1, ResetMode::SameStep)).unwrap();
    steady.step().unwrap();
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    for call in 0..500 {
        act(&mut steady, call);
        steady.step().unwrap();
    }
    assert_eq!(ALLOCATIONS.load(Ordering::Relaxed) - before, 0);
    assert!(steady.episodes().iter().all(|episode| *episode > 0));
    // A model with a controller of its own, which flies beside the policies of the others.
    let model = Loader::new().load_file(format!("{EXAMPLES}/waypoint_drone.xml")).unwrap().model;
    let mut simulation = Simulation::new(Arc::new(model), 9).unwrap();
    simulation.step(1).unwrap();
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    simulation.step(2000).unwrap();
    assert_eq!(ALLOCATIONS.load(Ordering::Relaxed) - before, 0);
    assert_eq!(simulation.failures().count(), 0);
}
