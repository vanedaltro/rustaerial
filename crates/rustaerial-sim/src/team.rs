use std::any::Any;
use std::fmt::{self, Debug, Formatter};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};

use rayon_core::{ThreadPool, ThreadPoolBuilder};

use crate::SimulationError;

/// Threads that do one piece of work after the other together, without allocating memory
/// for it. One of them, the lead, waits for work and shares it with the others, by
/// `rayon_core::join`.
///
/// The usual way would be `ThreadPool::install` from the thread of the caller.
/// But that puts each call into a queue that allocates memory now and then. The
/// lead belongs to the pool, so what it shares goes through memory that is there
/// already. It can only take what lives as long as itself, hence the work moves
/// to it and back. Make the work of a few pointers.
///
/// Threads do not survive a fork of the process: there, forget a team from before with
/// [`std::mem::forget`] and make a new one.
pub struct Team<W> {
    desk: Arc<Desk<W>>,
    pool: ThreadPool,
}

/// Where the caller and the lead meet.
///
/// A channel would do the same. But a caller that waits for a channel is parked, on macOS with
/// something that every thread keeps for ever and that is broken after a fork. This here is new
/// for each team.
struct Desk<W> {
    slot: Mutex<Slot<W>>,
    changed: Condvar,
}

enum Slot<W> {
    Empty,
    ToDo(W),
    /// The lead has the work.
    Busy,
    Done(Done<W>),
    /// The team is gone.
    Closed,
}

/// The work, and the panic if there was one.
type Done<W> = (W, Result<(), Box<dyn Any + Send>>);

impl<W> Desk<W> {
    /// Nothing panics while it holds the lock, so nothing is ever half done.
    fn slot(&self) -> MutexGuard<'_, Slot<W>> {
        self.slot.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Waits until `take` finds what it wants, and lets it change the slot.
    fn wait<X>(&self, mut take: impl FnMut(&mut Slot<W>) -> Option<X>) -> X {
        let mut slot = self.slot();
        loop {
            if let Some(found) = take(&mut slot) {
                self.changed.notify_all();
                return found;
            }
            slot = self.changed.wait(slot).unwrap_or_else(PoisonError::into_inner);
        }
    }

    /// The next work for the lead, or `None` at the end.
    fn next(&self) -> Option<W> {
        self.wait(|slot| match std::mem::replace(slot, Slot::Busy) {
            Slot::ToDo(work) => Some(Some(work)),
            Slot::Closed => Some(None),
            other => {
                *slot = other;
                None
            }
        })
    }

    fn give(&self, work: W) {
        let mut work = Some(work);
        self.wait(|slot| {
            // Another caller may still wait for its own.
            if matches!(slot, Slot::Empty) {
                *slot = Slot::ToDo(work.take()?);
                return Some(());
            }
            None
        });
    }

    fn take(&self) -> Done<W> {
        self.wait(|slot| match std::mem::replace(slot, Slot::Empty) {
            Slot::Done(done) => Some(done),
            other => {
                *slot = other;
                None
            }
        })
    }

    fn put(&self, slot: Slot<W>) {
        *self.slot() = slot;
        self.changed.notify_all();
    }
}

impl<W: Send + 'static> Team<W> {
    /// Starts this many threads. For each piece of work the lead calls `share`, which may
    /// use `rayon_core::join`.
    ///
    /// # Errors
    ///
    /// When the system does not give so many.
    pub fn new(
        threads: usize,
        share: impl Fn(&mut W) + Send + 'static,
    ) -> Result<Self, SimulationError> {
        let pool = ThreadPoolBuilder::new()
            .num_threads(threads)
            .thread_name(|number| format!("rustaerial-{number}"))
            .build()
            .map_err(|error| {
                SimulationError::Backend(format!("cannot start {threads} threads: {error}"))
            })?;
        let desk = Arc::new(Desk { slot: Mutex::new(Slot::Empty), changed: Condvar::new() });
        let own = Arc::clone(&desk);
        pool.spawn(move || {
            while let Some(mut work) = own.next() {
                let result = catch_unwind(AssertUnwindSafe(|| share(&mut work)));
                own.put(Slot::Done((work, result)));
            }
        });
        Ok(Self { desk, pool })
    }
}

impl<W> Team<W> {
    /// How many threads there are. The system has an upper limit for them.
    #[must_use]
    pub fn threads(&self) -> usize {
        self.pool.current_num_threads()
    }

    /// Does the work and gives it back, with the panic of a thread if there was one.
    pub fn run(&self, work: W) -> Done<W> {
        self.desk.give(work);
        // The lead catches every panic, so it answers as long as `self` exists.
        self.desk.take()
    }
}

impl<W> Drop for Team<W> {
    /// Lets the lead go home, or the pool would wait for it for ever.
    fn drop(&mut self) {
        self.desk.put(Slot::Closed);
    }
}

impl<W> Debug for Team<W> {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        f.debug_struct("Team").field("threads", &self.threads()).finish_non_exhaustive()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two callers at once each get their own work back, and a panic comes back with it.
    #[test]
    fn work_comes_back_to_who_gave_it() {
        let team = Team::new(2, |work: &mut (u32, u32)| {
            assert_ne!(work.0 % 100, 99, "on purpose");
            work.1 = 2 * work.0;
        })
        .unwrap();
        std::thread::scope(|scope| {
            for caller in 0..3 {
                let team = &team;
                scope.spawn(move || {
                    for number in (0..200).map(|number| 1000 * caller + number) {
                        let (work, result) = team.run((number, 0));
                        let is_good = number % 100 != 99;
                        assert_eq!(result.is_ok(), is_good);
                        assert_eq!(work, (number, if is_good { 2 * number } else { 0 }));
                    }
                });
            }
        });
    }
}
