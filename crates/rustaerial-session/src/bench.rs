//! How long a step takes on this machine.

use std::num::NonZero;
use std::thread::available_parallelism;
use std::time::{Duration, Instant, SystemTime};

use rustaerial::model::BatchState;
use rustaerial::sim::Snapshot;
use serde::{Deserialize, Serialize};

use crate::machine::Machine;
use crate::{CopyFailure, Data, LoadRequest, Session, SessionError};

/// How long one measurement takes. Much longer than the clock and the start of the
/// threads need, and short enough to fit between other programs.
const TARGET: Duration = Duration::from_millis(30);
/// Steps for each call. A learning task often makes about 10 for each decision. A single
/// copy gets more, as in a plain simulation.
const STEPS_IN_BATCH: usize = 10;
const STEPS_ALONE: usize = 1000;

/// What to measure.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct BenchRequest {
    /// The model and its start. Its numbers of copies and threads have no effect.
    pub load: LoadRequest,
    /// Numbers of copies. Without any: 1, 64, 1024 and 16384.
    #[serde(default)]
    pub copies: Vec<usize>,
    /// Numbers of threads. Without any: one, and as many as the machine has where there
    /// is enough to share.
    #[serde(default)]
    pub threads: Vec<usize>,
    /// How often everything is measured, at least once. Without a number, 25 times.
    #[serde(default)]
    pub rounds: Option<usize>,
}

/// The results, with everything that they depend on.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct BenchReport {
    /// Where it was measured.
    pub machine: Machine,
    /// The day, as in `2026-12-30`, in universal time.
    pub date: String,
    /// How the program was compiled.
    pub build: Build,
    /// The name of the model, empty if it has none.
    pub model: String,
    /// The integrator of the model.
    pub integrator: String,
    /// The length of a step in seconds.
    pub timestep: f64,
    /// The bits of the numbers in the simulation.
    pub bits: u32,
    /// How often everything was measured.
    pub rounds: usize,
    /// One result for each number of copies and threads.
    pub results: Vec<BenchResult>,
    /// Copies whose simulation failed. The measurement then ended early, and the results
    /// say nothing.
    pub failures: Vec<CopyFailure>,
}

/// How this program was compiled.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Build {
    /// The version of rustaerial.
    pub version: String,
    /// The version of the Rust compiler.
    pub compiler: String,
    /// How much the compiler optimised, from 0 to 3, or `s` or `z` for a small program.
    pub optimization: String,
    /// Whether it is a program whose speed means something: with full optimisation, and
    /// without the additional checks of a development build.
    pub is_optimized: bool,
}

/// The time of one combination. All times are in nanoseconds for a step of one copy: the
/// time of a call divided by its steps and copies.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct BenchResult {
    /// How many copies there were.
    pub copies: usize,
    /// How many threads shared them.
    pub threads: usize,
    /// How many steps each call made.
    pub steps_per_call: usize,
    /// The median of the rounds.
    pub median: f64,
    /// A quarter of the rounds was faster than this.
    pub lower_quarter: f64,
    /// A quarter of the rounds was slower than this.
    pub upper_quarter: f64,
    /// The fastest round.
    pub least: f64,
    /// Steps per second of all copies together, by the median.
    pub steps_per_second: f64,
}

struct Setting {
    session: Session,
    start: Snapshot<f64>,
    copies: usize,
    threads: usize,
    steps: usize,
    calls: u32,
    times: Vec<f64>,
}

/// Measures how long a step of a model takes. All combinations take turns, round after
/// round, so that another program does not disturb one of them alone. It takes about
/// 30 ms for each of them in each round.
///
/// # Errors
///
/// As for [`Session::load`], or when a number is zero.
pub fn bench(request: &BenchRequest) -> Result<BenchReport, SessionError> {
    let machine = Machine::now();
    let rounds = request.rounds.unwrap_or(25);
    if rounds == 0 {
        return Err(SessionError::Request("at least one round is needed".into()));
    }
    let all = available_parallelism().map_or(1, NonZero::get);
    let copies =
        if request.copies.is_empty() { &[1, 64, 1024, 16384][..] } else { &request.copies };
    let mut settings = Vec::new();
    for &copies in copies {
        let threads = if !request.threads.is_empty() {
            request.threads.clone()
        } else if all > 1 && copies > BatchState::<f64>::DEFAULT_WIDTH {
            vec![1, all]
        } else {
            vec![1]
        };
        for threads in threads {
            settings.push(Setting::new(&request.load, copies, threads)?);
        }
    }

    let mut failures = Vec::new();
    'rounds: for _ in 0..rounds {
        for setting in &mut settings {
            setting.measure()?;
            failures = setting.session.failures();
            if !failures.is_empty() {
                break 'rounds;
            }
        }
    }

    let first = &settings[0].session;
    let info = first.info();
    let integrator = match first.read("simulation/integrator", 0)? {
        Data::Text(name) => name,
        _ => String::new(),
    };
    Ok(BenchReport {
        machine,
        date: today(),
        build: Build::this(),
        model: info.model,
        integrator,
        timestep: info.timestep,
        bits: 64,
        rounds,
        results: settings.iter_mut().filter_map(Setting::result).collect(),
        failures,
    })
}

impl Setting {
    fn new(load: &LoadRequest, copies: usize, threads: usize) -> Result<Self, SessionError> {
        let load = LoadRequest { copies, threads: Some(threads), ..load.clone() };
        let mut session = Session::load(&load)?;
        session.simulation.set_threads(threads)?;
        let steps = if copies == 1 { STEPS_ALONE } else { STEPS_IN_BATCH };
        let start = session.simulation.save();
        let mut setting =
            Self { session, start, copies, threads, steps, calls: 1, times: Vec::new() };
        // The first call wakes the threads and fills the caches.
        setting.time()?;
        let once = setting.time()?.as_nanos().max(1);
        setting.calls = u32::try_from(TARGET.as_nanos() / once).unwrap_or(u32::MAX).max(1);
        Ok(setting)
    }

    /// The time of so many calls from the start.
    fn time(&mut self) -> Result<Duration, SessionError> {
        // Unlike a reset, this keeps the threads.
        let restored = self.session.simulation.restore(&self.start);
        restored.map_err(|error| SessionError::Engine(error.to_string()))?;
        let started = Instant::now();
        for _ in 0..self.calls {
            self.session.simulation.step(self.steps)?;
        }
        Ok(started.elapsed())
    }

    #[allow(clippy::cast_precision_loss, reason = "the numbers are far below 2^53")]
    fn measure(&mut self) -> Result<(), SessionError> {
        let time = self.time()?.as_secs_f64() * 1e9;
        let steps = self.steps as f64 * self.copies as f64 * f64::from(self.calls);
        self.times.push(time / steps);
        Ok(())
    }

    fn result(&mut self) -> Option<BenchResult> {
        self.times.sort_by(f64::total_cmp);
        let last = self.times.len().checked_sub(1)?;
        let at = |quarter: usize| self.times[last * quarter / 4];
        Some(BenchResult {
            copies: self.copies,
            threads: self.threads,
            steps_per_call: self.steps,
            median: at(2),
            lower_quarter: at(1),
            upper_quarter: at(3),
            least: at(0),
            steps_per_second: 1e9 / at(2),
        })
    }
}

impl Build {
    fn this() -> Self {
        let optimization = env!("RUSTAERIAL_OPT_LEVEL");
        Self {
            version: env!("CARGO_PKG_VERSION").into(),
            compiler: env!("RUSTAERIAL_COMPILER").into(),
            optimization: optimization.into(),
            is_optimized: optimization == "3" && !cfg!(debug_assertions),
        }
    }
}

fn today() -> String {
    let since = SystemTime::now().duration_since(SystemTime::UNIX_EPOCH).unwrap_or_default();
    date(since.as_secs() / 86_400)
}

/// The date so many days after 1 January 1970.
fn date(mut days: u64) -> String {
    let is_leap = |year: u64| {
        year.is_multiple_of(4) && (!year.is_multiple_of(100) || year.is_multiple_of(400))
    };
    let mut year = 1970;
    while days >= 365 + u64::from(is_leap(year)) {
        days -= 365 + u64::from(is_leap(year));
        year += 1;
    }
    let mut month = 1;
    for length in [31, 28 + u64::from(is_leap(year)), 31, 30, 31, 30, 31, 31, 30, 31, 30, 31] {
        if days < length {
            break;
        }
        days -= length;
        month += 1;
    }
    format!("{year}-{month:02}-{:02}", days + 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn days_become_dates() {
        // From the program `date` of the system.
        for (days, expected) in [
            (0, "1970-01-01"),
            (11_016, "2000-02-29"),
            (11_017, "2000-03-01"),
            (20_817, "2026-12-30"),
            (20_818, "2026-12-31"),
            (47_540, "2100-02-28"),
            (47_541, "2100-03-01"),
        ] {
            assert_eq!(date(days), expected);
        }
    }
}
