//! The operations that every interface of rustaerial shares: the command line, the
//! terminal app, the desktop app and the MCP server.
//!
//! A [`Session`] holds one model with one or many copies. Everything goes in and out
//! as plain data, which can be sent as JSON:
//!
//! ```
//! use rustaerial_session::{Change, Data, Length, LoadRequest, Session, Speed};
//!
//! # fn main() -> Result<(), rustaerial_session::SessionError> {
//! # let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/quadrotor.xml");
//! // `path` is that of `examples/quadrotor.xml`.
//! let mut session = Session::load(&LoadRequest {
//!     changes: vec![
//!         Change::new("body/chassis/mass", 1.5),
//!         Change::new("actuator/*/control", 1.5 * 9.81 / 4.0),
//!     ],
//!     settle_rotors: true,
//!     ..LoadRequest::file(path)
//! })?;
//!
//! let summary = session.run(Length::Seconds(2.0), Speed::Fast)?;
//! assert_eq!(summary.steps, 1000);
//! let Data::Number(height) = session.read("body/chassis/position/z", 0)? else { panic!() };
//! assert!((height - 1.0).abs() < 1e-3);
//!
//! // Everything has a name, a unit and a description.
//! for value in session.search("battery") {
//!     println!("{} [{}]: {}", value.path, value.unit, value.description);
//! }
//! # Ok(())
//! # }
//! ```
//!
//! # Names of values
//!
//! A path has the kind of the element, its name and the value:
//! `rotor/front_left/speed`. Two elements of different kinds can have the same name.
//! An element without a name has its number instead, as in `joint/@0`; this is its
//! place in the compiled model. In a name, `/`, `%`, `*`, a leading `@` and control
//! characters are written as in web addresses, so a rotor `a/b` is `rotor/a%2Fb`.
//!
//! A component has its own path, such as `body/chassis/position/x`. Where several
//! values can be chosen, the beginning of a path chooses all below it, and `*` stands
//! for any letters within one part: `rotor/*/speed`.
//!
//! # Sensors
//!
//! `sensor/<name>/value` is what a sensor shows, `samples` counts its readings, and `age`
//! tells how old the present one is. Its errors are parameters, such as `noise_density`,
//! and `present_bias` is what has become of its bias in each copy. `fault` is an input,
//! which can change for one copy at any time: `frozen`, `dropped`, `biased` by
//! `fault_bias`, or `none`.
//!
//! # What a change does
//!
//! [`ValueInfo::change`] tells when a value can be changed.
//!
//! - **Parameters** belong to the model and count for all copies. The model is built
//!   again from its description, so everything that follows from a parameter fits it:
//!   for example the speed that a rotor needs for a thrust. The state stays as it is.
//!   A changed parameter stays changed after a reset. Only a new load brings back
//!   what the file says, and the file itself is never changed.
//! - **Mass, centre of mass and inertia** are parameters too, but each copy has its
//!   own. Changing them for one copy changes only that one. The mass and the inertia
//!   are separate: who doubles the mass of a body usually wants to change its
//!   inertia too. As a mass changes, velocities stay as they are.
//! - **States and inputs** can differ between copies. Changed before the first step,
//!   they belong to the start, and a reset comes back to them. Changed later, they
//!   last until the reset.
//! - What the file calculated while it was read stays, for example a damping that it
//!   gives relative to the inertia.
//!
//! - Settings of contacts and of the solver can only change **at the start**, because they
//!   decide what the state holds.
//!
//! All changes of one call happen together or, if one is wrong, not at all.
//!
//! # Contacts
//!
//! [`Session::contacts`] tells where shapes touch, and [`Session::first_touch`] what
//! touched first. With the value `contact/mode` as `detect`, contacts are found but have
//! no force, for tasks in which a touch is a crash. A run warns once, in
//! [`RunSummary::warnings`], if there were more contacts than fit, or if the solver did
//! not finish.
//!
//! # Taking and dropping a load
//!
//! [`Session::attach`] lets an equality of the model hold two bodies where they are at that
//! moment, for example a gripper and what is between its fingers. [`Session::release`] lets go.
//!
//! # Earlier moments
//!
//! [`Session::keep_history`] remembers complete states during a run, within a limit for the
//! memory. A [`Reader`] reads any value from any of them, and [`Reader::loads`] tells which
//! forces act then. [`Session::read_recording`] gives
//! the same for a file that was recorded, so programs show both alike.
//!
//! [`Session::start_table`] keeps the rows of a recording in memory instead, for programs
//! that show parts of it or decide later whether they want a file.
//!
//! # What another program simulates
//!
//! After [`Session::follow`] a session makes no steps of its own, but takes the state of its
//! model from somewhere else, such as a training. All that looks at a session then shows that.
//!
//! # Flying by hand
//!
//! [`Session::fly`] puts a controller of the learning environments before every step, and
//! [`Session::steer`] tells it what is wanted. The control values that it gives are recorded
//! like any others.
//!
//! [`Session::hover`] does without a person who steers all the time: an autopilot holds the
//! vehicle in the air, or moves it as [`Session::set_course`] says.
//!
//! # Steady flight
//!
//! [`Session::trim`] finds a state in which nothing changes, such as a hover, a cruise or a turn,
//! and the control values for it. [`Session::begin`] puts all copies there, and a [`SavedStart`]
//! keeps it in a file for later. [`Session::linearize`] gives the linear model around a state,
//! and [`Session::sweep`] the steady states over a grid of speeds, angles and so on.
//!
//! # Pictures
//!
//! With the feature `render`, `Session::render` draws a copy into a PNG file. It is not on
//! by default, because the renderer is large and a program like the Python package can do
//! without it.
//!
//! # CAD files
//!
//! With the feature `cad`, `import_cad` makes a model of a CAD file. It is not on by default,
//! for the same reason.
//!
//! # Files from others
//!
//! A program that works for somebody else, such as an assistant, must not read or write
//! whatever a model names. [`Session::load_with`] and the other operations with `_with` in
//! their names use a [`Storage`] of the caller for every file.
//!
//! # Same results
//!
//! A run gives the same result to the last bit for any number of threads, at any
//! speed, with and without a recording, and also if it is interrupted and continued.

mod analysis;
mod attach;
mod autopilot;
mod bench;
mod contact;
mod convert;
mod data;
mod error;
mod fly;
mod follow;
mod history;
mod hover;
#[cfg(feature = "cad")]
mod import;
mod loads;
mod machine;
mod names;
mod outline;
mod record;
#[cfg(feature = "render")]
mod render;
mod replay;
mod run;
mod schedule;
mod session;
mod state_changes;
mod storage;
#[cfg(test)]
mod tests;
mod threads;
mod time;
mod values;

pub use analysis::{
    Analysis, FileRequest, Left, LinearSummary, LinearizeRequest, Mode, Number, SavedStart, Signal,
    Stretch, SweepPoint, SweepSummary, TrimSummary, Trimmed, axis_from_text, wanted_from_text,
};
pub use autopilot::{Autopilot, Course};
pub use bench::{BenchReport, BenchRequest, BenchResult, Build, bench};
pub use contact::{ContactInfo, TouchInfo};
pub use convert::{
    ConvertRequest, ConvertSummary, ConvertTarget, ModelForm, convert, convert_with,
    write_model_with,
};
pub use data::Data;
pub use error::{Problem, SessionError};
pub use fly::{FlyRequest, Flying};
pub use follow::{Elsewhere, Inlet};
pub use history::{History, Moment, Reader};
#[cfg(feature = "cad")]
pub use import::{
    AxesGuess, ImportPart, ImportRequest, ImportSummary, ImportedVehicle, MadeModel, import_cad,
};
pub use loads::{BodyAction, ContactAction, Loads, RotorAction, Vehicle};
pub use machine::Machine;
pub use outline::{Part, PartKind};
pub use record::{
    DEFAULT_RECORDING, RecordFormat, RecordRate, RecordRequest, RecordingSummary, Table,
    TableColumn, TableRequest,
};
#[cfg(feature = "render")]
pub use render::{RenderRequest, RenderSummary};
pub use replay::{Replay, ReplayRequest};
pub use run::{CopyFailure, Length, RunEnd, RunSummary, Speed};
pub use rustaerial::analysis::SpeedOf;
pub use rustaerial::analysis::request::{
    AxisRequest, Kind, LinearRequest, Prefer, SweepRequest, TrimRequest, Wanted,
};
pub use rustaerial::format::{Disk, Files};
#[cfg(feature = "cad")]
pub use rustaerial_cad::{BatterySettings, Confidence, MotorSettings, Settings, Unit};
pub use schedule::LaterChange;
pub use session::{Change, LoadRequest, ModelSource, Reading, Session, SessionInfo};
pub use storage::{Access, Storage};
pub use values::{ValueInfo, ValueKind, When};
