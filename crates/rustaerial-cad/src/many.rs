//! The same work for many things, on all processors.

use std::sync::OnceLock;
use std::sync::atomic::{AtomicUsize, Ordering};

/// The results of `work` for the numbers below `count`, in their order. They do not depend
/// on how many processors there are. The work can call this again.
pub(crate) fn map<T: Send + Sync>(count: usize, work: impl Fn(usize) -> T + Sync) -> Vec<T> {
    if count < 2 {
        return (0..count).map(work).collect();
    }
    let results: Vec<OnceLock<T>> = (0..count).map(|_| OnceLock::new()).collect();
    let next = AtomicUsize::new(0);
    let run = || {
        loop {
            let index = next.fetch_add(1, Ordering::Relaxed);
            let Some(result) = results.get(index) else { break };
            let _ = result.set(work(index));
        }
    };
    rayon_core::scope(|scope| {
        for _ in 1..rayon_core::current_num_threads().min(count) {
            scope.spawn(|_| run());
        }
        run();
    });
    results.into_iter().filter_map(OnceLock::into_inner).collect()
}
