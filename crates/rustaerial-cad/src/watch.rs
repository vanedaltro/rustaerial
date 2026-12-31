use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};

/// Shows how far reading a file or making a model is, and stops it. An interface shares it
/// with the thread that works.
#[derive(Debug, Default)]
pub struct Watch {
    is_cancelled: AtomicBool,
    done: AtomicUsize,
    all: AtomicUsize,
}

impl Watch {
    /// Makes [`read()`](crate::read()) and [`plan_watched`](crate::plan_watched) stop with an
    /// error, soon after the solid that they work on.
    pub fn cancel(&self) {
        self.is_cancelled.store(true, Ordering::Relaxed);
    }

    /// Whether [`cancel`](Self::cancel) was called.
    #[must_use]
    pub fn is_cancelled(&self) -> bool {
        self.is_cancelled.load(Ordering::Relaxed)
    }

    /// How many shapes are measured, and how many there are. The second is zero until the
    /// file is understood.
    #[must_use]
    pub fn progress(&self) -> (usize, usize) {
        (self.done.load(Ordering::Relaxed), self.all.load(Ordering::Relaxed))
    }

    pub(crate) fn begin(&self, all: usize) {
        self.done.store(0, Ordering::Relaxed);
        self.all.store(all, Ordering::Relaxed);
    }

    pub(crate) fn advance(&self) {
        self.done.fetch_add(1, Ordering::Relaxed);
    }
}
