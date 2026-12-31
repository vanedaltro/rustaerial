//! Lets other programs of the same user watch a training while it runs.
//!
//! A training opens a [`Broadcast`] if somebody asked for that, and [notes](Broadcast::note)
//! every step of its environments. `rustaerial tui --training` then finds it with
//! [`Folder::trainings`] and looks at it with a [`Watcher`].
//!
//! ```
//! use rustaerial_env::{BatchOptions, EnvBatch, Registry, Task};
//! use rustaerial_watch::{Broadcast, Options};
//! # use rustaerial_watch::Folder;
//! # use rustaerial_format::load_file;
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! # let examples = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
//! # let text = std::fs::read_to_string(format!("{examples}/hover.toml"))?;
//! # let folder = tempfile::tempdir()?;
//! # let task = Task::from_toml(&text)?;
//! # let path = std::path::Path::new(examples).join(&task.model);
//!
//! let model = load_file(&path)?.builder;
//! let options = BatchOptions { envs: 64, ..BatchOptions::default() };
//! let mut batch = EnvBatch::<f32>::new(&task, &model, &options, Registry::default())?;
//!
//! let options = Options { title: "hover, seed 1".into(), ..Options::default() };
//! # let options = Options { folder: Some(Folder::at(folder.path().join("a"))), ..options };
//! let mut broadcast = Broadcast::open(options)?;
//! // The file of the model, so that watchers can draw it.
//! broadcast.show(&batch, Some(&path));
//! for _ in 0..100 {
//!     batch.step()?;
//!     broadcast.note(&batch);
//! }
//! # Ok(())
//! # }
//! ```
//!
//! # What a training risks
//!
//! Nothing, whatever a watcher does:
//!
//! - [`Broadcast::note`] only reads, so results are the same to the last bit. It counts
//!   episodes, and about 30 times in a second leaves what it counted, and a copy of the
//!   environments that somebody looks at, for a thread of its own. It never waits for that
//!   thread, or for anybody else.
//! - That thread talks to the watchers, and waits for none of them. Who does not read gets only
//!   what is newest when it reads again, and after 10 s is left alone.
//! - There are limits for the number of watchers and the length of what they say. Who says
//!   something else than the format allows is told so and left alone. Nothing that a watcher
//!   can say changes the training.
//!
//! # Who can watch
//!
//! Programs of the same user on the same machine. There is no network port. Each training has a
//! local socket in a [`Folder`] that belongs to the user alone:
//!
//! | System | Folder |
//! |---|---|
//! | Linux, macOS | `/tmp/rustaerial-<number of the user>`, with the mode 0700. It does not depend on variables, which are often different where a training was started |
//! | Windows | `rustaerial\trainings` in the local data of the user (`%LOCALAPPDATA%`), which other users cannot open unless somebody changed that |
//!
//! The variable `RUSTAERIAL_TRAININGS` names another one. A socket is called
//! `<process>-<number>.sock`. The training keeps the file `<process>-<number>.lock` beside it
//! locked while it lives. What a crash left behind is removed when somebody looks for trainings.
//!
//! # Format
//!
//! Version 1. Both sides send lines of JSON in UTF-8, each an object with one key that says what
//! it is. So `nc -U /tmp/rustaerial-501/1234-0.sock` is enough to look at one.
//!
//! The training says:
//!
//! | Line | When | Content |
//! |---|---|---|
//! | `{"training": {...}}` | First, and when it goes on with other environments | [`Training`] |
//! | `{"points": {...}}` | After that everything so far, and then what is new | [`Points`] |
//! | `{"progress": {...}}` | Twice in a second | [`Progress`] |
//! | `{"state": {...}}` | Up to 30 times in a second, if asked for | [`State`] |
//! | `{"problem": "..."}` | When a request makes no sense | A text for people |
//! | `{"end": {}}` | Last, if the training ended in order | |
//!
//! A watcher can say `{"watch": 5}` to see the state of environment 5 from now on, instead of
//! any other, and `{"watch": null}` to see none. This is all.
//!
//! Lines have at most [`LONGEST_MESSAGE`] and [`LONGEST_REQUEST`] bytes. Readers ignore keys that
//! they do not know inside of these objects. Anything else that changes makes a new version, and
//! `version` in the first line will always be where it is.

mod broadcast;
mod folder;
mod format;
mod history;
mod post;
mod socket;
#[cfg(test)]
mod tests;
mod watcher;

pub use broadcast::{Broadcast, Options};
pub use folder::Folder;
pub use format::{
    Episode, LONGEST_MESSAGE, LONGEST_REQUEST, MOST_POINTS, Message, Point, Points, Progress,
    Request, State, Training, VERSION,
};
pub use watcher::{End, Seen, Watcher};
