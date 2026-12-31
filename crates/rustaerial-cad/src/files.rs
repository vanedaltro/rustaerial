use std::fs::OpenOptions;
use std::io::{self, Write as _};
use std::path::{Path, PathBuf};

use crate::source::{self, SETTINGS};
use crate::{CadError, Settings};

/// A file that was made, in memory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelFile {
    /// Where it belongs, seen from the folder of the model, with `/` between folders.
    pub path: String,
    /// What is in it.
    pub content: Vec<u8>,
}

impl ModelFile {
    /// Whether a file on the disk has the same settings. It then stays as it is, with the
    /// comments that somebody wrote in it.
    fn is_kept(&self, path: &Path) -> bool {
        if !self.path.ends_with(SETTINGS) {
            return false;
        }
        let settings = |text: &str| Settings::from_toml(text).ok();
        let old = source::text(path).ok().and_then(|text| settings(&text));
        old.is_some() && old == std::str::from_utf8(&self.content).ok().and_then(settings)
    }
}

/// A model and the files that it names. The first one is the model.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ModelFiles {
    /// All files.
    pub files: Vec<ModelFile>,
}

impl ModelFiles {
    /// The text of the model.
    #[must_use]
    pub fn model(&self) -> &str {
        self.files.first().map_or("", |file| std::str::from_utf8(&file.content).unwrap_or(""))
    }

    /// Adds the settings of the import, which name the CAD file as seen from `folder`. Opened
    /// as a [`Source`](crate::Source), they give the same model again.
    ///
    /// # Errors
    ///
    /// If the CAD file is not there any more or its path cannot be written as text, or if a
    /// file of the model would take its place, which nothing may ever replace.
    pub fn with_settings(
        mut self,
        settings: &Settings,
        cad: impl AsRef<Path>,
        folder: impl AsRef<Path>,
    ) -> Result<Self, CadError> {
        let (cad, folder) = (cad.as_ref(), folder.as_ref());
        let file = source::seen_from(cad, folder)?;
        let real = |path: &Path| path.canonicalize().ok();
        if self.files.iter().any(|own| real(&folder.join(&own.path)) == real(cad)) {
            let text = "is the drawing itself, and a file of the model would replace it";
            return Err(CadError::new(&cad.display().to_string(), text)
                .help("choose another folder or name for the model"));
        }
        let settings = Settings { file, ..settings.clone() };
        let model = self.files.first().map_or("model.xml", |file| &file.path);
        let path = format!("{}{SETTINGS}", model.strip_suffix(".xml").unwrap_or(model));
        self.files.push(ModelFile { path, content: settings.to_toml()?.into_bytes() });
        Ok(self)
    }

    /// Which of the files are already in a folder and would be replaced. Settings that say
    /// the same are not.
    #[must_use]
    pub fn existing(&self, folder: impl AsRef<Path>) -> Vec<PathBuf> {
        let paths = self.files.iter().map(|file| folder.as_ref().join(&file.path));
        // A link that leads nowhere is there too.
        let is_there = |path: &PathBuf| path.symlink_metadata().is_ok();
        paths
            .zip(&self.files)
            .filter(|(path, file)| is_there(path) && !file.is_kept(path))
            .map(|(path, _)| path)
            .collect()
    }

    /// Writes them into a folder, which is made if there is none, and returns the path of
    /// the model. Files that are there are only replaced if `replace` is true.
    ///
    /// # Errors
    ///
    /// If a file is already there or cannot be written.
    pub fn save(&self, folder: impl AsRef<Path>, replace: bool) -> Result<PathBuf, CadError> {
        let folder = folder.as_ref();
        if !replace && let [first, others @ ..] = &*self.existing(folder) {
            let others = match others.len() {
                0 => String::new(),
                count => format!(", and so are {count} other files of the model"),
            };
            let text = format!("is already there{others}");
            return Err(CadError::new(&first.display().to_string(), text)
                .help("choose another folder or name, or allow to replace files"));
        }
        for file in &self.files {
            let path = folder.join(&file.path);
            if file.is_kept(&path) {
                continue;
            }
            write(&path, &file.content, replace).map_err(|error| {
                CadError::new(&path.display().to_string(), format!("cannot be written: {error}"))
            })?;
        }
        Ok(folder.join(self.files.first().map_or("", |file| &file.path)))
    }
}

fn write(path: &Path, content: &[u8], replace: bool) -> io::Result<()> {
    if let Some(folder) = path.parent() {
        std::fs::create_dir_all(folder)?;
    }
    let mut options = OpenOptions::new();
    options.write(true);
    if replace {
        options.create(true).truncate(true);
    } else {
        // Refuses a file that another program has made in the meantime.
        options.create_new(true);
    }
    options.open(path)?.write_all(content)
}
