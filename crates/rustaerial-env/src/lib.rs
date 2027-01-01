//! Learning environments: many copies of a model, each with observations, rewards and
//! episodes that begin again by themselves.
//!
//! ```
//! use rustaerial_env::{BatchOptions, EnvBatch, Registry, Task};
//! # use rustaerial_format::load_file;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let examples = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
//! let task = Task::from_toml(&std::fs::read_to_string(format!("{examples}/hover.toml"))?)?;
//! let model = load_file(format!("{examples}/{}", task.model))?.builder;
//!
//! let options = BatchOptions { envs: 64, seed: 1, ..BatchOptions::default() };
//! let mut batch = EnvBatch::<f32>::new(&task, &model, &options, Registry::default())?;
//! for _ in 0..100 {
//!     // A policy would look at `batch.observations()`.
//!     batch.actions_mut().fill(-0.25);
//!     batch.step()?;
//!     assert_eq!(batch.rewards().len(), 64);
//! }
//! assert_eq!(batch.layout().observations[0].name, "target_offset/x");
//! # Ok(())
//! # }
//! ```
//!
//! # A step
//!
//! One call of [`EnvBatch::step`] does this with every environment, shared among threads:
//!
//! 1. It cuts the action to its range, and keeps it if actions arrive late. Before every
//!    engine step, the action term turns it into control values. [`Task::steps_per_action`]
//!    engine steps follow.
//! 2. Commands change, such as a target that moves.
//! 3. Observations, rewards and ends are calculated from the new state.
//! 4. The episode ends if an end term has caught any agent, or something is not finite. If
//!    not, it runs out of time after [`Task::time_limit`]. The two are never true together.
//! 5. If it is over, the last observation, the reason and the sums of the rewards are kept,
//!    and the next episode begins. [`ResetMode`] says in which call.
//!
//! An episode begins like this: the state of the model, then the random terms in their order,
//! then the commands, then rotors that turn as fast as the starting action asks. Sensors show
//! the truth until their first measurement.
//!
//! # Several agents
//!
//! A model can have several vehicles. Then every environment has all of them, they can touch,
//! and arrays have a row for each. An episode is over for all agents at once.
//!
//! [`View::touch`] says what a vehicle touched during the last action.
//!
//! # Actions
//!
//! The action `motor` sets actuators. With `rates`, `attitude`, `velocity` and `position`
//! controllers inside the engine do that, at their own rate. All their numbers are from -1 to
//! 1, and a thrust of zero carries the vehicle. Their gains follow from the model, and
//! [`EnvBatch::task`] shows them; every one can be set instead.
//!
//! # Random numbers
//!
//! They depend on the seed, the number of the environment, the number of the episode since
//! the seed was given, and the purpose: never on threads or on how long other episodes were.
//!
//! What differs between episodes is written as a [`Distribution`]: a number, `[low, high]`, or
//! `{ mean, deviation, limits }`.
//!
//! # Earlier observations
//!
//! With the setting `history = 3`, any observation shows its last three values, the present
//! one first. Before the first action all are the same.
//!
//! # Terms
//!
//! A [`Task`] names its terms, and a [`Registry`] finds them. There are three ways to add one:
//! an [`Entry`] in Rust, which works on one agent at a time in all threads; an [`OwnTerm`],
//! which gets the whole batch; or writing [`EnvBatch::commands_mut`] between steps.
//!
//! `examples` has eight tasks: hovering, following a trajectory, racing through gates, landing,
//! the failure of a rotor, a load on a rope, taking a box, and a formation of 32 drones. Each says how a policy could cheat, and why that does not pay.

mod airframe;
mod batch;
mod distribution;
mod draw;
mod episode;
mod error;
mod own;
mod pilot;
mod plan;
mod registry;
mod settings;
mod setup;
mod tables;
mod task;
mod terms;
mod touch;
mod view;

pub use batch::{BatchOptions, EnvBatch, ResetMode, SavedBatch};
pub use distribution::Distribution;
pub use draw::{Draw, EPISODE_STREAM};
pub use error::EnvError;
pub use own::{OwnFunction, OwnInput, OwnKind, OwnTerm};
pub use pilot::Pilot;
pub use plan::Layout;
pub use registry::{Action, Command, End, Entry, Make, Observe, Randomise, Registry, Reward};
pub use rustaerial_sim::multirotor::Vehicle;
pub use settings::{Settings, Value};
pub use setup::{CommandPlace, Field, Setup};
pub use task::{Task, TermSpec};
pub use touch::Touch;
pub use view::View;
