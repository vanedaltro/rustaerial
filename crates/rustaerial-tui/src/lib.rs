//! The terminal app: `rustaerial tui` shows and controls simulations in a terminal, also over
//! a slow connection.
//!
//! What it shows is a `Screen`: plain data that takes keys and gives a
//! picture of characters. It knows no terminal, so it is tested without one, by comparing it
//! with stored screens. There are two: `flight` for a model or a recording, and `training`
//! for a training that runs.
//!
//! ```text
//! simulation thread                             main thread
//! rustaerial_live::Simulation  --moments-->  Screen --characters--> show --changes--> terminal
//!      ^                                        |                     |
//!      |----------------orders------------------|<--------keys--------|
//! ```
//!
//! - [`rustaerial_live`] has the open model with its threads. The desktop app uses it too, so
//!   both do the same, with the operations of the session.
//! - `show` draws at most 30 times in a second, and sends only what changed. A terminal that
//!   is slow holds up this thread alone.
//! - `terminal` takes the terminal and gives it back, whatever happens.

mod chart;
mod drawn;
mod flight;
mod keys;
mod list;
mod paper;
mod prompt;
mod scene;
mod screen;
mod shell;
mod show;
mod source;
mod terminal;
#[cfg(test)]
mod testing;
mod text;
mod theme;
mod training;

use std::error::Error;
use std::fmt::{self, Display, Formatter};

use rustaerial_session::SessionError;

pub use source::Source;
pub use theme::Look;

/// Why the app could not begin, or did not end as somebody wanted.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum TuiError {
    /// There is no terminal that can show it, or it went away.
    Terminal(String),
    /// What should be shown cannot be opened.
    Session(SessionError),
    /// The simulation had failed, and nobody reset it before the end.
    Simulation(String),
    /// Something was not finished when it ended, for example a recording.
    Unfinished(String),
    /// A mistake in this program. Has what it said about it.
    Broken(String),
    /// The system asked it to end, with this signal.
    Signal(i32),
}

impl Display for TuiError {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Self::Terminal(text) | Self::Simulation(text) | Self::Unfinished(text) => {
                f.write_str(text)
            }
            Self::Session(error) => error.fmt(f),
            Self::Broken(said) => write!(f, "this is a mistake in rustaerial: {said}"),
            Self::Signal(signal) => write!(f, "ended by signal {signal}"),
        }
    }
}

impl Error for TuiError {}

impl From<SessionError> for TuiError {
    fn from(error: SessionError) -> Self {
        Self::Session(error)
    }
}

/// Shows it in the terminal of this process until somebody ends it. The terminal is as before
/// when this returns, whatever it returns.
///
/// # Errors
///
/// See [`TuiError`]. After a signal, which only Unix has, the caller should end in the way of
/// the system, with `end_by`.
pub fn run(source: &Source, look: Look) -> Result<(), TuiError> {
    // First what is quick to find out: a large model takes a while.
    terminal::check()?;
    let bell = screen::Bell::default();
    let screen = source.open(&bell)?;
    let theme = theme::Theme::new(look, theme::Colours::detect());
    show::show(shell::Shell::new(screen, theme), &bell)
}

/// Ends the process as the signal would have done without the app, so that the program that
/// started it sees that.
#[cfg(unix)]
pub fn end_by(signal: i32) {
    // There is none that this does not know, or it would not have been listened to.
    let _ = signal_hook::low_level::emulate_default_handler(signal);
}
