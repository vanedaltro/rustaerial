//! How many threads a run gains from.

use std::num::NonZero;
use std::thread::available_parallelism;

use rustaerial::Model;
use rustaerial::model::{BatchState, Integrator};

/// The work in nanoseconds that a call needs for threads to gain from it, see
/// `docs/benchmarks.md`.
const WORTH_SHARING: f64 = 250_000.0;

/// The number of threads that is fastest for calls that make so many steps each. The
/// results do not depend on it.
///
/// Threads share blocks of copies, so a single block has no use for more than one.
/// And waking them up takes longer than a few steps of a few copies.
pub(crate) fn best(model: &Model<f64>, copies: usize, steps: u64, steps_per_call: u64) -> usize {
    let blocks = copies.div_ceil(BatchState::<f64>::DEFAULT_WIDTH);
    #[allow(clippy::cast_precision_loss, reason = "this is an estimate")]
    let work = copies as f64 * steps_per_call.min(steps) as f64 * step_time(model);
    if blocks < 2 || work < WORTH_SHARING {
        return 1;
    }
    available_parallelism().map_or(1, NonZero::get).min(blocks)
}

/// About how many nanoseconds a step takes on an Apple M2. Only the order of
/// magnitude matters.
fn step_time(model: &Model<f64>) -> f64 {
    let count = |list: usize| f64::from(u32::try_from(list).unwrap_or(u32::MAX));
    let once = 150.0 * count(model.bodies().len() - 1) + 80.0 * count(model.rotors().len());
    match model.options().integrator {
        Integrator::RungeKutta4 => 2.5 * once,
        Integrator::Euler | Integrator::ImplicitFast => once,
    }
}
