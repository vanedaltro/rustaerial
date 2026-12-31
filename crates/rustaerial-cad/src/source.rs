//! Where an import begins: a CAD file, or the settings of an earlier import.

use std::path::{Component, Path, PathBuf};

use crate::read::{self, UNKNOWN};
use crate::{CadError, Format, Settings};

/// How the names of files with settings end.
pub(crate) const SETTINGS: &str = ".import.toml";

/// The most bytes of a file with settings. One with 5000 parts has less than two million.
const MOST: u64 = 16 << 20;

/// A CAD file and what is decided about it.
#[derive(Clone, Debug, PartialEq)]
pub struct Source {
    /// The CAD file.
    pub path: PathBuf,
    /// The settings, which are the usual ones for a CAD file that was opened itself.
    pub settings: Settings,
}

impl Source {
    /// Whether a file with this name belongs into an import: settings, or a CAD file, also of a
    /// format that cannot be read.
    #[must_use]
    pub fn is_for(path: &Path) -> bool {
        is_settings(path)
            || match Format::of(&path.to_string_lossy()) {
                Ok(_) => true,
                Err(error) => error.problem != UNKNOWN,
            }
    }

    /// Opens a CAD file, or a TOML file with settings whose `file` names one. Only the
    /// settings are read.
    ///
    /// # Errors
    ///
    /// If the settings cannot be read, are wrong or name no file.
    pub fn open(path: impl Into<PathBuf>) -> Result<Self, CadError> {
        let path = path.into();
        if !is_settings(&path) {
            return Ok(Self { path, settings: Settings::default() });
        }
        let named = |error: CadError| CadError { file: path.display().to_string(), ..error };
        let settings = Settings::from_toml(&text(&path)?).map_err(named)?;
        if settings.file.is_empty() {
            return Err(named(CadError::new("", "does not name the CAD file"))
                .help("add a line such as file = \"vehicle.step\" at its top"));
        }
        let folder = path.parent().unwrap_or(Path::new(""));
        Ok(Self { path: folder.join(&settings.file), settings })
    }
}

fn is_settings(path: &Path) -> bool {
    path.extension().is_some_and(|ending| ending.eq_ignore_ascii_case("toml"))
}

/// The text of a file with settings.
pub(crate) fn text(path: &Path) -> Result<String, CadError> {
    let bytes = read::content(path, MOST + 1)?;
    let fail = |problem: &str| CadError::new(&path.display().to_string(), problem);
    if bytes.len() as u64 > MOST {
        return Err(fail("is too large for settings of an import"));
    }
    String::from_utf8(bytes).map_err(|_| fail("is not text in UTF-8"))
}

/// The path of a file as seen from a folder that need not be there yet, with `/` between
/// folders as on all systems.
pub(crate) fn seen_from(file: &Path, folder: &Path) -> Result<String, CadError> {
    let fail = |problem: String| CadError::new(&file.display().to_string(), problem);
    let error = |error: std::io::Error| fail(format!("cannot be found: {error}"));
    let to = file.canonicalize().map_err(error)?;
    // Links in the part that is there change what `..` means.
    let folder = std::path::absolute(folder).map_err(error)?;
    let there = folder.ancestors().find_map(|own| Some((own, own.canonicalize().ok()?)));
    let from = match &there {
        Some((own, real)) => real.join(folder.strip_prefix(own).unwrap_or(Path::new(""))),
        None => folder.clone(),
    };
    let same = from.components().zip(to.components()).take_while(|(a, b)| a == b).count();
    let steps: Vec<Component> = if same == 0 {
        // On another drive of Windows.
        return to.to_str().map(str::to_owned).ok_or_else(|| fail("is not valid Unicode".into()));
    } else {
        let up = from.components().skip(same).map(|_| Component::ParentDir);
        up.chain(to.components().skip(same)).collect()
    };
    let steps: Option<Vec<&str>> = steps.iter().map(|own| own.as_os_str().to_str()).collect();
    let steps = steps.ok_or_else(|| fail("has a path that is not valid Unicode".into()))?;
    Ok(steps.join("/"))
}
