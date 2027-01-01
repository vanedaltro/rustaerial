//! Reads vehicle and world descriptions: MuJoCo XML with an aerial block, and
//! URDF.
//!
//! Loading has two stages:
//!
//! 1. The files are read into a [`Document`], which keeps every element with its
//!    place. [`Loader::read_document`] stops here.
//! 2. The document is checked and compiled into a [`Loaded`]: the model that the
//!    engine simulates, and the [`Scene`](rustaerial_model::scene::Scene) with
//!    what the engine does not need.
//!
//! All mistakes are reported together, each with its place. What is not supported
//! gives a warning, which [`Loader::strict`] makes an error.
//!
//! A [`Document`] can be written again, also with its aerial block in another
//! [`Form`]. [`aerial_schema`] describes the block for editors.
//!
//! MuJoCo 4.2.0 defines what a file means. Where this reader is stricter on
//! purpose, it refuses the file: `nan` as a number, XML entities, and attitudes
//! or positions that are infinite.

mod aerial;
mod check;
mod compile;
mod defaults;
mod document;
mod files;
mod include;
mod jsbsim;
pub mod known;
mod loader;
mod memory;
mod names;
mod paths;
mod pose;
mod report;
mod settings;
mod urdf;
mod value;
mod write;
mod xml;

pub use aerial::aerial_schema;
pub use document::{Attribute, Children, Document, Element, Node};
pub use files::{Disk, Files, Folder, MAX_FILE_SIZE, Memory};
pub use loader::{Loaded, Loader, load_file};
pub use memory::bytes_for_copies;
pub use report::{LoadError, Message, Place, Report, Severity};
pub use write::{Form, WrittenFile};
