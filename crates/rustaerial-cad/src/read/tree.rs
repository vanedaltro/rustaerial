//! Builds an assembly from a format with triangles.

use std::sync::Arc;

use rustaerial_math::Frame;

use super::file_name;
use crate::mesh::Checked;
use crate::names::{self, Names};
use crate::{Assembly, CadError, Format, Note, Part, Settings, UnitSource, Watch};

pub(super) struct Tree<'a> {
    pub assembly: Assembly,
    /// What messages call the file.
    file: &'a str,
    settings: &'a Settings,
    watch: &'a Watch,
    names: Names,
    /// Whether one part is around all others. Its name then says nothing in a path.
    has_one_root: bool,
    triangles: usize,
}

impl<'a> Tree<'a> {
    pub fn new(
        file: &'a str,
        format: Format,
        unit: UnitSource,
        settings: &'a Settings,
        watch: &'a Watch,
    ) -> Self {
        let assembly = Assembly {
            file: file_name(file).to_owned(),
            format,
            unit,
            parts: Vec::new(),
            shapes: Vec::new(),
            joints: Vec::new(),
            notes: Vec::new(),
        };
        let names = Names::default();
        Self { assembly, file, settings, watch, names, has_one_root: false, triangles: 0 }
    }

    /// Says that the first part has all others in it.
    pub fn with_one_root(self, has_one_root: bool) -> Self {
        Self { has_one_root, ..self }
    }

    /// The name of the file without its ending, for what has no name in it.
    pub fn stem(&self) -> String {
        let file = &self.assembly.file;
        names::of_part(file.rsplit_once('.').map_or(file, |(stem, _)| stem), "part")
    }

    /// Adds a part and returns its number.
    pub fn part(
        &mut self,
        name: &str,
        parent: Option<usize>,
        frame: Frame<f64>,
        shape: Option<usize>,
    ) -> Result<usize, CadError> {
        let most = self.settings.limits.parts;
        if self.assembly.parts.len() >= most {
            return Err(CadError::new(self.file, format!("has more than {most} parts"))
                .help("raise 'parts' in the 'limits' of the settings"));
        }
        let name = names::of_part(name, "part");
        let around = parent.filter(|parent| *parent > 0 || !self.has_one_root);
        let prefix = around.map(|parent| format!("{}/", self.assembly.parts[parent].path));
        let path = self.names.once(&format!("{}{name}", prefix.unwrap_or_default()), "#");
        self.assembly.parts.push(Part {
            name,
            path,
            parent,
            frame,
            shape,
            features: Arc::default(),
        });
        Ok(self.assembly.parts.len() - 1)
    }

    /// Keeps shapes, which parts can then have.
    pub fn shapes(&mut self, checked: Vec<Checked>) -> Result<Vec<Known>, CadError> {
        let mut found = Vec::with_capacity(checked.len());
        for Checked { shape, problems } in checked {
            if self.watch.is_cancelled() {
                return Err(super::cancelled(self.file));
            }
            self.count(shape.surface.as_ref().map_or(0, |own| own.triangles.len()))?;
            let name = shape.name.clone();
            let number = (shape.surface.is_some() || shape.volume.is_some()).then(|| {
                self.assembly.shapes.push(Arc::new(shape));
                self.assembly.shapes.len() - 1
            });
            found.push(Known { name, shape: number, problems });
        }
        Ok(found)
    }

    /// Fails if there are more triangles than allowed with these.
    fn count(&mut self, triangles: usize) -> Result<(), CadError> {
        self.triangles += triangles;
        let most = self.settings.limits.triangles;
        if self.triangles > most {
            return Err(too_many(self.file, most));
        }
        Ok(())
    }

    /// Notes what was repaired or is wrong with a part.
    pub fn problems(&mut self, part: usize, problems: Vec<String>) {
        let path = &self.assembly.parts[part].path;
        self.assembly.notes.extend(problems.into_iter().map(|text| Note::of(path, text)));
    }

    pub fn note(&mut self, text: impl Into<String>) {
        self.assembly.notes.push(Note::new(text));
    }

    /// Puts the shapes that came out of one thing into the part of it, or, if there are
    /// several, into parts in it. What is wrong with them is said for the first part only.
    pub fn fill(&mut self, part: usize, shapes: &mut [Known]) -> Result<(), CadError> {
        self.watch.advance();
        let frame = self.assembly.parts[part].frame;
        let is_single = shapes.len() == 1;
        for Known { name, shape, problems } in shapes {
            let index = if is_single {
                self.assembly.parts[part].shape = *shape;
                part
            } else {
                self.part(name, Some(part), frame, *shape)?
            };
            self.problems(index, std::mem::take(problems));
        }
        Ok(())
    }
}

/// A shape that is in the assembly.
pub(super) struct Known {
    pub name: String,
    /// `None` if nothing is known of it.
    pub shape: Option<usize>,
    pub problems: Vec<String>,
}

pub(super) fn too_many(file: &str, most: usize) -> CadError {
    CadError::new(file, format!("has more than {most} triangles"))
        .help("raise 'triangles' in the 'limits' of the settings, or use a simpler shape")
}
