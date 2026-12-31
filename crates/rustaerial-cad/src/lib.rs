//! Turns CAD files into models that fly.
//!
//! The way from a file to a model has five steps, each a function with plain data in and
//! out, so that every interface can show what happens between them:
//!
//! 1. [`read()`] turns a file into an [`Assembly`]: a tree of [`Part`]s with names, places,
//!    colours, triangles and volumes.
//! 2. [`suggest()`] looks for what the file does not say, such as rotors. Each
//!    [`Suggestion`] has a reason. [`Settings::add`] puts it into the settings, where it
//!    has no effect until somebody confirms it.
//! 3. [`plan()`] puts the assembly and the [`Settings`] together into a [`Plan`]: bodies with
//!    their mass, shapes for display and contact, and rotors.
//! 4. [`Plan::files`] writes the model and its meshes, in memory.
//! 5. [`ModelFiles::save`] puts them on the disk, and replaces nothing without being asked.
//!
//! [`import()`] does the first four. [`Source`] opens a CAD file or the settings of an earlier
//! import, and [`ModelFiles::with_settings`] adds the settings to a model, so that the import
//! can be repeated. What a person decides is only in the settings, which are
//! a readable file. The same file and settings always give the same model.
//!
//! All numbers are in SI units, whatever the units of the file.
//!
//! ```
//! use rustaerial_cad::{Settings, Watch, import};
//!
//! # let step = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/cad/quadcopter.step");
//! # let toml = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/cad/quadcopter.import.toml");
//! let settings = Settings::from_toml(&std::fs::read_to_string(toml)?)?;
//! let import = import(step, &settings, &Watch::default())?;
//! assert_eq!(import.plan.rotors.len(), 4);
//! let folder = tempfile::tempdir()?;
//! let model = import.files.save(folder.path(), false)?;
//! rustaerial_format::load_file(model)?;
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

mod assembly;
mod choice;
mod collision;
mod drag;
mod error;
mod files;
mod many;
mod mass;
mod mesh;
mod names;
mod plan;
mod read;
mod settings;
mod source;
mod suggest;
mod surface;
mod unit;
mod watch;
mod write;

use std::path::Path;

pub use assembly::{Assembly, Feature, FeatureKind, JointHint, Part, Shape};
pub use choice::{Confidence, Joint, JointKind, Rotor, Sensor, SensorKind, Spin, UnitChoice};
pub use collision::{Collision, CollisionSettings, Piece, collision, collision_watched};
pub use drag::{Drag, drag};
pub use error::{CadError, Note};
pub use files::{ModelFile, ModelFiles};
pub use mass::Mass;
pub use plan::{Look, Plan, PlannedBody, draft, plan, plan_watched};
pub use read::{Format, read, read_bytes};
pub use settings::{
    AxesSettings, BatterySettings, Direction, Limits, MassSettings, MotorSettings, PartSettings,
    Role, Settings,
};
pub use source::Source;
pub use suggest::{Suggestion, joint_at, rotor_at, sensor_at, suggest};
pub use surface::Surface;
pub use unit::{Unit, UnitSource};
pub use watch::Watch;

/// A file with everything that was made of it.
#[derive(Clone, Debug)]
pub struct Import {
    /// What the file has.
    pub assembly: Assembly,
    /// What the file does not say and the settings do not have yet.
    pub suggestions: Vec<Suggestion>,
    /// What the model consists of.
    pub plan: Plan,
    /// The model and its meshes.
    pub files: ModelFiles,
}

/// Reads a CAD file and makes a model of it. Writes nothing to the disk.
///
/// # Errors
///
/// If the file cannot be used, the settings do not fit it, or something has to be decided
/// first, such as the unit of an STL file.
pub fn import(
    path: impl AsRef<Path>,
    settings: &Settings,
    watch: &Watch,
) -> Result<Import, CadError> {
    let assembly = read(path, settings, watch)?;
    let suggestions = suggest(&assembly, settings);
    let plan = plan_watched(&assembly, settings, watch)?;
    let files = plan.files()?;
    Ok(Import { assembly, suggestions, plan, files })
}
