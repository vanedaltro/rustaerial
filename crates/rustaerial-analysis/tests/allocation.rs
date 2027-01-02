//! Counts the memory that evaluations and the solver allocate.

// A global allocator needs unsafe code; this one only counts and passes on.
#![allow(unsafe_code)]

use std::alloc::{GlobalAlloc, Layout, System};
use std::path::Path;
use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use rustaerial_analysis::Evaluator;
use rustaerial_analysis::solve::{Equations, Search, Solver, Unknown};
use rustaerial_format::load_file;
use rustaerial_model::{Range, State};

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

/// How often memory is allocated while `work` runs.
fn count(work: impl FnOnce()) -> usize {
    let before = ALLOCATIONS.load(Ordering::Relaxed);
    work();
    ALLOCATIONS.load(Ordering::Relaxed) - before
}

/// The nearest point of an ellipse to (2, 1).
struct Ellipse;

impl Equations for Ellipse {
    fn evaluate(&mut self, x: &[f64], left: &mut [f64]) -> Option<f64> {
        left[0] = x[0] * x[0] + 4.0 * x[1] * x[1] - 1.0;
        Some((x[0] - 2.0).powi(2) + (x[1] - 1.0).powi(2))
    }
}

// One test, because others at the same time would count too.
#[test]
fn nothing_allocates_once_it_is_made() {
    for (path, height) in [("quadrotor.xml", 1.0), ("aircraft/courier/courier.xml", 100.0)] {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples").join(path);
        let model = Arc::new(load_file(path).expect("it loads").model);
        let mut evaluator = Evaluator::new(Arc::clone(&model));
        let mut state = State::new(&*model);
        state.positions[2] = height;
        state.velocities[0] = 15.0;
        let count = count(|| {
            for _ in 0..50 {
                evaluator.accelerations(&state).expect("it fits");
                evaluator.settle(&mut state, true).expect("it fits");
            }
        });
        assert_eq!(count, 0);
    }

    let range = Range { lower: -3.0, upper: 3.0 };
    let unknowns = [Unknown { start: 0.5, range, scale: 1.0 }; 2];
    let mut solver = Solver::new(2, 1);
    let count = count(|| {
        let ending = solver.solve(&mut Ellipse, &unknowns, &Search::default());
        assert!(ending.is_best && ending.freedom == 1);
    });
    assert_eq!(count, 0);
}
