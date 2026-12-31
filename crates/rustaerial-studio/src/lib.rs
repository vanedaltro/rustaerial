//! The desktop app: a window that shows a model while it is simulated.
//!
//! What it does is in plain Rust and tested without a window: a [`Document`] is an open model
//! with its run, a recording, the plots and what is chosen. The [`window`] only shows it, and
//! turns clicks and keys into calls. The document, its threads and all that is not about this
//! window are in [`rustaerial_live`], which the terminal app uses too.

pub mod gamepad;
pub mod importing;
pub mod window;

pub use gamepad::{Gamepads, Pad, PadButton, PadHolder};
pub use importing::Importing;
pub use rustaerial_live::{
    Controls, Document, Drawing, FlightKey, Hands, Level, Mark, Marks, OpenRequest, Orbit, Origin,
    Picture, Plots, Recording, Simulation, Sticks, Still, Timeline, View, document, drawing, pick,
    plots, simulation,
};
pub use window::Studio;

/// How GPUI wants the colours of a pixel.
pub(crate) const PIXELS: rustaerial_render::PixelOrder = rustaerial_render::PixelOrder::Bgra;
