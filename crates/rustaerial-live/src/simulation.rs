//! The thread that simulates.

use std::io;
use std::ops::ControlFlow;
use std::sync::mpsc::{Receiver, RecvTimeoutError, Sender, channel};
use std::thread::{Builder, JoinHandle};
use std::time::{Duration, Instant};

use rustaerial_session::{Length, RunEnd, RunSummary, Session, SessionError, Speed};

/// The speeds that a program lets a person choose. 1 is real time.
pub const SPEEDS: [f64; 8] = [0.1, 0.25, 0.5, 1.0, 2.0, 4.0, 8.0, 16.0];

/// What a user can set about the run. It belongs to the simulation thread, and orders
/// change it.
#[derive(Clone, Debug, PartialEq)]
pub struct Controls {
    /// Whether time goes on.
    pub is_running: bool,
    /// How many simulated seconds pass in each real one.
    pub speed: f64,
    /// Whether the machine is too slow for this speed.
    pub is_late: bool,
    /// Why it stopped by itself, or why the last order was not possible.
    pub problem: Option<String>,
    /// Whether the simulation failed, so that it goes on only after a reset.
    pub has_failed: bool,
}

impl Default for Controls {
    fn default() -> Self {
        Self { is_running: false, speed: 1.0, is_late: false, problem: None, has_failed: false }
    }
}

impl Controls {
    /// Keeps what went wrong with an order, for people to read.
    pub fn note<T>(&mut self, result: Result<T, SessionError>) -> Option<T> {
        match result {
            Ok(value) => Some(value),
            Err(error) => {
                self.problem = Some(error.to_string());
                None
            }
        }
    }
}

impl Controls {
    /// Keeps how a run ended. After a failure, it is no longer running.
    pub(crate) fn note_run(&mut self, result: Result<RunSummary, SessionError>) {
        let Some(summary) = self.note(result) else {
            self.is_running = false;
            return;
        };
        self.has_failed = summary.end == RunEnd::Failed;
        if self.has_failed {
            self.is_running = false;
            self.problem = summary.failures.first().map(|failure| {
                let (time, quantity) = (failure.time, failure.quantity.to_lowercase());
                format!(
                    "The simulation failed after {time:.3} s: its {quantity} grew without limit. \
                     This is the last valid moment. Reset to run again."
                )
            });
        } else if let Some(warning) = summary.warnings.first() {
            self.problem = Some(warning.clone());
        }
    }
}

type Order = Box<dyn FnOnce(&mut Session, &mut Controls) + Send>;

/// A session that runs on its own thread. The thread ends when this is dropped.
#[derive(Debug)]
pub struct Simulation {
    orders: Option<Sender<Order>>,
    thread: Option<JoinHandle<()>>,
}

/// The time between two looks at the orders, and between two states to show.
const TICK: Duration = Duration::from_millis(10);
/// Time that a slow machine does not catch up with. A short pause of the system is no reason
/// to run slower, but nobody wants to see minutes rush by.
const FORGOTTEN: Duration = Duration::from_millis(100);

impl Simulation {
    /// Takes over a session, which waits until an order says that it runs.
    ///
    /// `publish` sees the session about every 10 ms while it runs, and after orders. The
    /// simulation waits for it, so it has to be quick.
    ///
    /// # Errors
    ///
    /// If the system gives no thread.
    pub fn start(
        session: Session,
        publish: impl FnMut(&Session, &Controls) + Send + 'static,
    ) -> io::Result<Self> {
        let (orders, received) = channel();
        let thread = Builder::new()
            .name("simulation".into())
            .spawn(move || simulate(session, &received, publish))?;
        Ok(Self { orders: Some(orders), thread: Some(thread) })
    }

    /// Does something with the session between two steps, for example changes a value,
    /// makes a single step or starts a recording. It returns at once; the thread does it
    /// within about 10 ms, and in the order in which they were asked. It does not change how
    /// fast the time of the simulation goes.
    pub fn ask(&self, order: impl FnOnce(&mut Session, &mut Controls) + Send + 'static) {
        if let Some(orders) = &self.orders {
            // It fails only if the thread ended by a panic, which has been shown.
            let _ = orders.send(Box::new(order));
        }
    }
}

impl Drop for Simulation {
    fn drop(&mut self) {
        // Without a sender, the thread finds that nobody is there.
        self.orders = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

/// Which simulated time belongs to the present.
struct Pace {
    /// A real moment, and the time of the session that belongs to it.
    since: Instant,
    from: f64,
    speed: f64,
}

impl Pace {
    /// How many steps are missing until now. Falls back if there are too many.
    fn due(&mut self, session: &Session, controls: &mut Controls) -> u64 {
        if self.speed != controls.speed {
            *self = Self { since: Instant::now(), from: session.time(), speed: controls.speed };
        }
        let wanted = self.from + self.since.elapsed().as_secs_f64() * self.speed;
        let missing = wanted - session.time();
        controls.is_late = missing > FORGOTTEN.as_secs_f64() * self.speed;
        if controls.is_late {
            self.from -= missing;
        }
        let steps = missing / session.model().options().timestep;
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "it stays in range by itself"
        )]
        let steps = steps.floor() as u64;
        steps
    }
}

fn simulate(
    mut session: Session,
    orders: &Receiver<Order>,
    mut publish: impl FnMut(&Session, &Controls),
) {
    let mut controls = Controls::default();
    let mut pace: Option<Pace> = None;
    publish(&session, &controls);
    loop {
        let mut next = if controls.is_running {
            let started = Instant::now();
            let now = || Pace { since: started, from: session.time(), speed: controls.speed };
            let pace = pace.get_or_insert_with(now);
            let steps = pace.due(&session, &mut controls);
            run(&mut session, &mut controls, steps);
            orders.recv_timeout(TICK.saturating_sub(started.elapsed()))
        } else {
            pace = None;
            orders.recv().map_err(|_| RecvTimeoutError::Disconnected)
        };
        // All that wait, so that many small orders cost only one look.
        loop {
            match next {
                Ok(order) => {
                    let steps = session.info().steps;
                    order(&mut session, &mut controls);
                    if session.info().steps != steps {
                        // A single step or a reset.
                        pace = None;
                    }
                }
                Err(RecvTimeoutError::Timeout) => break,
                Err(RecvTimeoutError::Disconnected) => return,
            }
            next = orders.try_recv().map_err(|error| match error {
                std::sync::mpsc::TryRecvError::Empty => RecvTimeoutError::Timeout,
                std::sync::mpsc::TryRecvError::Disconnected => RecvTimeoutError::Disconnected,
            });
        }
        publish(&session, &controls);
    }
}

/// Makes some steps, or as many as fit into a tick.
fn run(session: &mut Session, controls: &mut Controls, steps: u64) {
    let started = Instant::now();
    let watch = &mut |_: &Session| {
        if started.elapsed() < TICK { ControlFlow::Continue(()) } else { ControlFlow::Break(()) }
    };
    controls.note_run(session.run_watched(Length::Steps(steps), Speed::Fast, watch));
}

#[cfg(test)]
mod tests {
    use std::sync::mpsc;

    use rustaerial_session::{Change, LoadRequest};

    use super::*;

    const LONG: Duration = Duration::from_secs(20);

    fn example() -> Session {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
        let mut session = Session::load(&LoadRequest::file(path)).unwrap();
        session.change(&[Change::new("actuator/*/control", 3.0)]).unwrap();
        session
    }

    /// The requirement: watching a run does not change it.
    #[test]
    fn a_run_with_orders_gives_the_same_as_without() {
        let (sender, times) = mpsc::channel();
        let simulation = Simulation::start(example(), move |session, _| {
            let _ = sender.send(session.time());
        });
        let simulation = simulation.unwrap();
        simulation.ask(|_, controls| controls.is_running = true);
        while times.recv_timeout(LONG).unwrap() < 0.1 {
            // Each one interrupts the run.
            simulation.ask(|_, controls| controls.speed = 2.0);
        }
        let (sender, result) = mpsc::channel();
        simulation.ask(move |session, controls| {
            controls.is_running = false;
            sender.send((session.time(), session.read_all("*", 0).unwrap())).unwrap();
        });
        let (time, watched) = result.recv_timeout(LONG).unwrap();
        drop(simulation);

        let mut alone = example();
        alone.run(Length::Seconds(time), Speed::Fast).unwrap();
        assert_eq!(alone.time(), time);
        assert_eq!(alone.read_all("*", 0).unwrap(), watched);
    }

    /// Steering gives a hundred orders in a second.
    #[test]
    fn many_orders_do_not_change_how_fast_time_goes() {
        let simulation = Simulation::start(example(), |_, _| {}).unwrap();
        simulation.ask(|_, controls| controls.is_running = true);
        let started = Instant::now();
        while started.elapsed() < Duration::from_millis(600) {
            simulation.ask(|_, _| {});
            std::thread::sleep(Duration::from_millis(1));
        }
        let (sender, time) = mpsc::channel();
        simulation.ask(move |session, _| sender.send((session.time(), Instant::now())).unwrap());
        let (time, now) = time.recv_timeout(LONG).unwrap();
        let real = now.duration_since(started).as_secs_f64();
        // Never ahead. A busy machine can make it late.
        assert!(time <= real && time > 0.3 * real, "{time} of {real}");
    }

    #[test]
    fn a_paused_run_waits_and_makes_single_steps() {
        let (sender, seen) = mpsc::channel();
        let simulation = Simulation::start(example(), |_, _| {}).unwrap();
        let times = |steps: u64| {
            let sender = sender.clone();
            simulation.ask(move |session, _| {
                session.step(steps).unwrap();
                sender.send(session.time()).unwrap();
            });
            seen.recv_timeout(LONG).unwrap()
        };
        assert_eq!(times(0), 0.0);
        std::thread::sleep(Duration::from_millis(50));
        assert_eq!(times(0), 0.0);
        assert_eq!(times(3), 0.006);
    }

    #[test]
    fn a_failure_stops_the_run_and_is_said() {
        let mut session = example();
        session.change(&[Change::new("body/chassis/velocity/x", 1e200)]).unwrap();
        let (sender, seen) = mpsc::channel();
        let publish = move |_: &Session, controls: &Controls| {
            let _ = sender.send(controls.clone());
        };
        let simulation = Simulation::start(session, publish).unwrap();
        simulation.ask(|_, controls| controls.is_running = true);
        loop {
            let controls = seen.recv_timeout(LONG).unwrap();
            if let Some(problem) = controls.problem {
                assert!(problem.contains("failed after") && !controls.is_running, "{problem}");
                return;
            }
        }
    }
}
