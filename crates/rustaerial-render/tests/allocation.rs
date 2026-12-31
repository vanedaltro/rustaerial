//! Counts the memory that a world allocates when it shows another state.

// A global allocator needs unsafe code; this one only counts and passes on.
#![allow(unsafe_code)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use rustaerial_model::State;
use rustaerial_render::World;

struct Counter;

static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

// SAFETY: every call goes to the system allocator unchanged. `realloc` uses these two.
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

#[test]
fn another_state_allocates_nothing() {
    // It has cameras that follow a centre of mass, which is the longest way.
    let file = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/cameras.xml");
    let loaded = rustaerial_format::load_file(file).unwrap();
    let model = Arc::new(loaded.model);
    let mut world = World::new(Arc::clone(&model), &loaded.scene).unwrap();
    let mut state = State::new(&model);
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    for _ in 0..1000 {
        state.positions[0] += 0.01;
        world.update(&state).unwrap();
        assert!(world.camera(1).is_some());
    }
    assert_eq!(ALLOCATIONS.load(Ordering::Relaxed) - before, 0);
    assert!((world.body(1).unwrap().position.x - 10.1).abs() < 1e-9);
}
