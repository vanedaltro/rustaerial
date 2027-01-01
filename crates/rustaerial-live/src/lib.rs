//! What the desktop app and the terminal app share: a model that is open and simulated while
//! a person looks at it.
//!
//! It knows nothing about windows or terminals, so everything here is tested without them: a
//! [`Document`] is an open model with its run, a recording, the plots and what is chosen. A
//! program only shows it, and turns clicks and keys into calls.
//!
//! # Threads
//!
//! ```text
//! simulation thread         drawing thread             thread of the program
//! Simulation     --moment-->  Drawing      --picture-->  window or terminal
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
//!   It begins the next picture only when the program took the last one. A program that shows
//!   no picture, or is hidden, therefore costs no drawing. The graphics card is opened for the
//!   first picture, so without one everything else still works.
//! - The program never waits for either of them.
//!
//! What the user does goes to the simulation as orders, see [`Simulation::ask`], which use
//! the operations of the session, like every other interface.

pub mod document;
pub mod drawing;
pub mod flying;
mod kept;
pub mod marks;
pub mod orbit;
pub mod pick;
pub mod plots;
pub mod simulation;
pub mod timeline;

pub use document::{Document, OpenRequest, Origin, Recording};
pub use drawing::{Drawing, Picture, Still, View};
pub use flying::{FlightKey, Hands, Level, Sticks};
pub use marks::{Mark, Marks, marks_now};
pub use orbit::Orbit;
pub use plots::Plots;
pub use simulation::{Controls, Simulation};
pub use timeline::Timeline;
