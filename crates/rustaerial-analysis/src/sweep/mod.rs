//! Steady states over a grid of flights, such as all speeds and attitudes of a transition.
//!
//! ```no_run
//! # use std::sync::Arc;
//! use rustaerial_analysis::sweep::{Axis, Sweep};
//! use rustaerial_analysis::{Evaluator, Flight, Number, Trim};
//! # use rustaerial_model::State;
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let model = Arc::new(rustaerial_format::load_file("examples/quadrotor.xml")?.model);
//! let sweep = Sweep::new(vec![
//!     Axis::even("speed", 0.0, 20.0, 21),
//!     Axis::even("climb angle", -0.3, 0.3, 7),
//! ])?;
//! let evaluator = Evaluator::new(Arc::clone(&model));
//! let map = sweep.run(&evaluator, 8, &State::new(&model), |values| {
//!     let mut trim = Trim::new(&model, 1, Flight::level(values[0]));
//!     trim.flight.climb = Number::Given(values[1]);
//!     Ok(trim)
//! })?;
//! for point in map.points() {
//!     println!("{:?}: {}", point.values, point.mark());
//! }
//! # Ok(())
//! # }
//! ```
//!
//! # Where the searches begin
//!
//! The first point, which has the first value of each axis, begins at the state that is given. So
//! this should be an easy one, such as a hover. Every other point begins where a neighbour has
//! ended that is nearer to the first one. If a point has no steady state from there, it is tried
//! again from each other neighbour that has one. So a region behind a corner is found too, if it
//! hangs together with the rest.
//!
//! With [`Preference::Nearest`], starts are also wishes. So each point is
//! then the nearest to its neighbour, and not to what the trim says. Another preference, such as
//! the least power, can have several best places. So each point is also searched from the given
//! start, and the better answer stays: none is worse than that of a trim alone.
//!
//! Each round of points only looks at the rounds before it, so the map is the same to the last bit
//! whatever the number of threads.

mod grid;
mod map;

use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread;

use rustaerial_model::State;

pub use grid::Axis;
pub use map::{Map, Mark, Point};

use crate::{Evaluator, Found, Preference, Trim, TrimError, Trimmer};
use grid::Grid;

/// The most bytes that all states of a map can have together.
const MOST_BYTES: usize = 1 << 30;
/// The most threads, far above any machine of today.
const MOST_THREADS: usize = 1024;

/// A grid of flights.
#[derive(Clone, Debug, PartialEq)]
pub struct Sweep {
    grid: Grid,
}

/// A point to be solved, and the one where its search begins.
#[derive(Clone, Copy)]
struct Job {
    point: usize,
    begin: Option<usize>,
}

impl Sweep {
    /// Over all combinations of the values of these axes. The last one changes fastest in the
    /// order of the points.
    ///
    /// # Errors
    ///
    /// When an axis has no values or some that are not finite, or when there are more than a
    /// million points.
    pub fn new(axes: Vec<Axis>) -> Result<Self, TrimError> {
        Ok(Self { grid: Grid::new(axes)? })
    }

    /// How many points there are.
    #[must_use]
    pub fn size(&self) -> usize {
        self.grid.size()
    }

    /// About how many bytes of memory the map needs, from above, for a model with this state.
    #[must_use]
    pub fn bytes(&self, state: &State<f64>) -> usize {
        self.size().saturating_mul(numbers_of(state)).saturating_mul(8)
    }

    /// Solves all points, with as many threads, at most as many as the machine can run at the same
    /// time. `describe` gets the values of a point in the order of the axes, and says what to look
    /// for there. `start` has everything that the trim does not ask for.
    ///
    /// A point without a steady state is no error: see [`Point::mark`].
    ///
    /// # Errors
    ///
    /// - When the evaluator was [told to stop](Evaluator::stop_when).
    /// - When the map would need more than a gigabyte.
    /// - The error of the first point whose trim is not possible for this model, with its values.
    pub fn run(
        &self,
        evaluator: &Evaluator<f64>,
        threads: usize,
        start: &State<f64>,
        describe: impl Fn(&[f64]) -> Result<Trim, TrimError> + Sync,
    ) -> Result<Map, TrimError> {
        let grid = &self.grid;
        start.check(evaluator.model())?;
        let numbers = numbers_of(start);
        if self.bytes(start) > MOST_BYTES {
            return Err(TrimError::new(format!(
                "{} points with states of {numbers} numbers each need too much memory; take {} \
                 points at most",
                grid.size(),
                MOST_BYTES / 8 / numbers.max(1)
            )));
        }
        let mut found: Vec<Option<Found>> = vec![None; grid.size()];
        let solve = |jobs: &[Job], found: &mut Vec<Option<Found>>| -> Result<(), TrimError> {
            let before = &*found;
            let answers =
                in_parallel(threads, jobs, evaluator, |evaluator, job| -> Result<Found, _> {
                    evaluator.go_on()?;
                    let mut trim = describe(&grid.values(job.point))?;
                    let neighbour = job.begin.and_then(|begin| before[begin].as_ref());
                    if let Some(neighbour) = neighbour {
                        trim.begin_at(neighbour);
                        // The search from the given start looks at other places too.
                        trim.search.slides = 0;
                    }
                    let state = neighbour.map_or(start, |neighbour| &neighbour.state);
                    let near = Trimmer::with_evaluator(evaluator.clone(), &trim)?.find(state)?;
                    let Preference::Least(measure) = trim.preference else { return Ok(near) };
                    if neighbour.is_none() {
                        return Ok(near);
                    }
                    // The neighbour can be at a place that was the best there and is not here.
                    let trim = describe(&grid.values(job.point))?;
                    let alone = Trimmer::with_evaluator(evaluator.clone(), &trim)?.find(start)?;
                    let mut cost = |found: &Found| -> Result<f64, TrimError> {
                        evaluator.accelerations(&found.state)?;
                        Ok(evaluator.measure(&found.state, trim.body, &measure))
                    };
                    let is_less = alone.is_steady()
                        && (!near.is_steady() || {
                            let [near, alone] = [cost(&near)?, cost(&alone)?];
                            // So that rounding does not choose.
                            alone < near - 1e-6 * near.abs()
                        });
                    Ok(if is_less { alone } else { near })
                });
            for (job, answer) in jobs.iter().zip(answers) {
                let answer =
                    answer.map_err(|error: TrimError| error.at(&grid.describe(job.point)))?;
                let place = &mut found[job.point];
                if place.as_ref().is_none_or(|old| is_better(&answer, old)) {
                    *place = Some(answer);
                }
            }
            Ok(())
        };
        let is_steady =
            |found: &[Option<Found>], at: usize| found[at].as_ref().is_some_and(Found::is_steady);

        // All points of a level have their neighbours towards the first point one level below.
        let mut first = vec![None; grid.size()];
        for level in grid.levels() {
            let job = |point: usize| {
                let begin = grid.below(point).find(|below| is_steady(&found, *below));
                Job { point, begin }
            };
            let jobs: Vec<_> = level.into_iter().map(job).collect();
            for job in &jobs {
                first[job.point] = job.begin;
            }
            solve(&jobs, &mut found)?;
        }
        // Only neighbours that became steady in the round before are new. So each is tried once at
        // most, and this ends.
        let steady = |found: &[Option<Found>]| -> Vec<bool> {
            (0..grid.size()).map(|at| is_steady(found, at)).collect()
        };
        let mut new = steady(&found);
        while new.contains(&true) {
            let before = steady(&found);
            for side in 0..2 * grid.axes().len() {
                let jobs: Vec<_> = (0..grid.size())
                    .filter(|point| !is_steady(&found, *point))
                    .filter_map(|point| Some((point, grid.neighbour(point, side)?)))
                    .filter(|(point, begin)| new[*begin] && first[*point] != Some(*begin))
                    .map(|(point, begin)| Job { point, begin: Some(begin) })
                    .collect();
                solve(&jobs, &mut found)?;
            }
            new = steady(&found);
            new.iter_mut().zip(before).for_each(|(new, before)| *new &= !before);
        }
        let found = found.into_iter().enumerate();
        let points =
            found.filter_map(|(at, found)| Some(Point { values: grid.values(at), found: found? }));
        Ok(Map { points: points.collect(), grid: grid.clone() })
    }
}

/// Whether this answer should replace another one for the same point.
fn is_better(new: &Found, old: &Found) -> bool {
    let left = |found: &Found| found.left.iter().map(|left| left.share * left.share).sum::<f64>();
    match (new.is_steady(), old.is_steady()) {
        (is_new, is_old) if is_new != is_old => is_new,
        (true, _) => false,
        _ => left(new) < left(old),
    }
}

/// How many numbers a state has, about.
fn numbers_of(state: &State<f64>) -> usize {
    let lists = [
        &state.positions,
        &state.velocities,
        &state.activations,
        &state.controls,
        &state.joint_forces,
        &state.properties,
    ];
    let lists: usize = lists.iter().map(|list| list.len()).sum();
    // The rest has a fixed size for each body and rotor, and then there are the names.
    lists + 64 * (state.masses.len() + state.rotors.len()) + 512
}

/// Gives each job to the next thread that is free. The answers come in the order of the jobs.
pub(crate) fn in_parallel<J: Sync, R: Send>(
    threads: usize,
    jobs: &[J],
    evaluator: &Evaluator<f64>,
    work: impl Fn(&mut Evaluator<f64>, &J) -> R + Sync,
) -> Vec<R> {
    let most = thread::available_parallelism().map_or(1, std::num::NonZero::get);
    let threads = threads.clamp(1, most.min(MOST_THREADS)).min(jobs.len());
    let next = AtomicUsize::new(0);
    let run = || {
        let mut evaluator = evaluator.clone();
        let mut answers = Vec::new();
        loop {
            let number = next.fetch_add(1, Ordering::Relaxed);
            let Some(job) = jobs.get(number) else { return answers };
            answers.push((number, work(&mut evaluator, job)));
        }
    };
    let mut all = if threads <= 1 {
        run()
    } else {
        thread::scope(|scope| {
            let workers: Vec<_> = (0..threads).map(|_| scope.spawn(run)).collect();
            let join = |worker: thread::ScopedJoinHandle<'_, _>| {
                worker.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic))
            };
            workers.into_iter().flat_map(join).collect()
        })
    };
    all.sort_unstable_by_key(|(number, _)| *number);
    all.into_iter().map(|(_, answer)| answer).collect()
}
