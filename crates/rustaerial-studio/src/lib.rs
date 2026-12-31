//! The desktop app: a window that shows a model while it is simulated.
//!
//! What it does is in plain Rust and tested without a window: a [`Document`] is an open model
//! with its run, a recording, the plots and what is chosen. The [`window`] only shows it, and
//! turns clicks and keys into calls.
//!
//! # Threads
//!
//! ```text
//! simulation thread         drawing thread             thread of the window
//! Simulation     --moment-->  Drawing      --picture-->  Studio
//!      ^                         ^------------view-----------|
//!      |-----------------------orders-------------------------|
//! ```
//!
//! - The simulation owns the [`Session`](rustaerial_session::Session) and never waits for
//!   anybody. About every 10 ms it leaves a [`Moment`](rustaerial_session::Moment) where the
//!   others find it: a copy of everything that is different then. Pictures, plots and numbers
//!   are only ever made from such copies, so they cannot change a result.
//! - The drawing thread draws the newest moment, or an earlier one that somebody looks at, and
//!   leaves out those that came in between.
//!   It begins the next picture only when the window took the last one. A window that shows
//!   nothing, or is hidden, therefore costs no drawing.
//! - The window never waits for either of them.
//!
//! What the user does goes to the simulation as orders, see [`Simulation::ask`], which use
//! the operations of the session, like every other interface.

pub mod document;
pub mod drawing;
pub mod flying;
pub mod gamepad;
pub mod importing;
mod kept;
pub mod marks;
pub mod orbit;
pub mod pick;
pub mod plots;
pub mod simulation;
pub mod timeline;
pub mod window;

pub use document::{Document, OpenRequest, Origin, Recording};
pub use drawing::{Drawing, Picture, Still, View};
pub use flying::{FlightKey, Hands, Level, Sticks};
pub use gamepad::{Gamepads, Pad, PadButton, PadHolder};
pub use importing::Importing;
pub use marks::{Mark, Marks};
pub use orbit::Orbit;
pub use plots::Plots;
pub use simulation::{Controls, Simulation};
pub use timeline::Timeline;
pub use window::Studio;
