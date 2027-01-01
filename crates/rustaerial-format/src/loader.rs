use std::path::Path;

use rustaerial_model::scene::Scene;
use rustaerial_model::{Model, ModelBuilder};

use crate::compile::attach::read_models;
use crate::document::Document;
use crate::files::{Disk, Files};
use crate::known::MUJOCO;
use crate::report::{LoadError, Message, Place, Report};
use crate::write::{Form, WrittenFile};
use crate::{check, compile, include, jsbsim, memory, urdf};

/// A model that was loaded.
#[derive(Clone, Debug)]
pub struct Loaded {
    /// What the engine simulates.
    pub model: Model<f64>,
    /// What `model` was built from. It can be changed and built again, or built
    /// for `f32`.
    pub builder: ModelBuilder,
    /// What the engine does not need: sites, shapes, cameras and so on.
    pub scene: Scene,
    /// The content of the files.
    pub document: Document,
    /// What has no effect. Empty in strict mode.
    pub warnings: Report,
}

/// Loads models, with settings for how.
///
/// ```
/// use rustaerial_format::Loader;
///
/// let text = r#"
/// <mujoco>
///   <worldbody>
///     <body name="pendulum" pos="0 0 1">
///       <joint name="pivot" axis="0 1 0" dampnig="0.1"/>
///       <inertial pos="0 0 -0.5" mass="1" diaginertia="0.01 0.01 0.01"/>
///     </body>
///   </worldbody>
/// </mujoco>"#;
/// let error = Loader::new().load_text(text, "pendulum.xml").unwrap_err();
/// let expected = "pendulum.xml:5:40: error: <joint>: unknown attribute 'dampnig'; \
///                 did you mean 'damping'?";
/// assert_eq!(error.to_string(), expected);
///
/// let loaded = Loader::new().load_text(&text.replace("dampnig", "damping"), "pendulum.xml")?;
/// assert_eq!(loaded.model.joint_named("pivot"), Some(0));
/// # Ok::<(), rustaerial_format::LoadError>(())
/// ```
#[derive(Clone, Copy)]
pub struct Loader<'f> {
    files: &'f dyn Files,
    is_strict: bool,
    start: Option<&'f str>,
}

impl Default for Loader<'_> {
    fn default() -> Self {
        Self::new()
    }
}

impl<'f> Loader<'f> {
    /// Reads files from the disk and allows warnings.
    #[must_use]
    pub fn new() -> Self {
        Self { files: &Disk, is_strict: false, start: None }
    }

    /// The same, but with files from somewhere else. All files are read this way:
    /// the model, what it includes, meshes and tables.
    #[must_use]
    pub fn with_files(self, files: &'f dyn Files) -> Self {
        Self { files, ..self }
    }

    /// The same, but every warning is an error.
    #[must_use]
    pub fn strict(self) -> Self {
        Self { is_strict: true, ..self }
    }

    /// The same, but an aircraft of JSBSim begins with the initial conditions in this file,
    /// which is in its folder. `.xml` can be missing in the name.
    ///
    /// The scene then has a keyframe with this name, and the world is at its place on Earth,
    /// with its wind. For other models this has no effect.
    #[must_use]
    pub fn with_start(self, name: &'f str) -> Self {
        Self { start: Some(name), ..self }
    }

    /// Loads a file.
    ///
    /// # Errors
    ///
    /// Lists everything that is wrong with the file.
    pub fn load_file(&self, path: impl AsRef<Path>) -> Result<Loaded, LoadError> {
        let mut report = Report::default();
        let document = self.document_of(path.as_ref(), &mut report);
        self.finish(document, report)
    }

    /// Loads a model from a text. `path` says where it would be, which matters
    /// for the files that it names. It can be empty.
    ///
    /// # Errors
    ///
    /// Lists everything that is wrong with the text.
    pub fn load_text(&self, text: &str, path: &str) -> Result<Loaded, LoadError> {
        let mut report = Report::default();
        let document = include::read_text(text, path, self.files, &mut report);
        self.finish(document, report)
    }

    /// Reads a file and what it includes, without looking at what it means. For
    /// programs that change or convert files.
    ///
    /// # Errors
    ///
    /// If a file cannot be read or is not XML.
    pub fn read_document(&self, path: impl AsRef<Path>) -> Result<(Document, Report), LoadError> {
        let mut report = Report::default();
        let document = self.document_of(path.as_ref(), &mut report);
        let report = report.finish(self.is_strict)?;
        // Without a document there is an error in the report.
        let document = document.ok_or_else(|| LoadError { report: report.clone() })?;
        Ok((document, report))
    }

    /// Reads a model and gives its files with the aerial blocks in another form. The
    /// first is the main file. Others follow if they change: included files, and the
    /// models that are attached. See [`Document::converted`].
    ///
    /// # Errors
    ///
    /// If a file cannot be read or is not XML.
    pub fn convert_file(
        &self,
        path: impl AsRef<Path>,
        form: Form,
    ) -> Result<(Vec<WrittenFile>, Report), LoadError> {
        let (document, mut report) = self.read_document(path)?;
        let as_it_is = |document, _: &mut Report| Some(document);
        let attached = read_models(&document, self.files, as_it_is, &mut report);
        let report = report.finish(self.is_strict)?;
        let mut files = document.converted(form);
        for model in attached {
            let (written, is_changed) = model.document.changed_to(form);
            for file in written.into_iter().filter(|_| is_changed) {
                // Several models can attach the same one.
                if files.iter().all(|other| other.path != file.path) {
                    files.push(file);
                }
            }
        }
        Ok((files, report))
    }

    /// Reads an aircraft of JSBSim and gives it as a model in our own format, with a name for
    /// the new file. It flies in the same way, and begins with the
    /// [initial conditions](Self::with_start) if there are any. What is not simulated is left
    /// out, and the report says so.
    ///
    /// # Errors
    ///
    /// If something is wrong with the files, or if it is another kind of model.
    pub fn convert_aircraft(
        &self,
        path: impl AsRef<Path>,
        new: &str,
        form: Form,
    ) -> Result<(WrittenFile, Report), LoadError> {
        let (document, mut report) = self.read_document(path)?;
        let root = document.root();
        if root.name() != "fdm_config" {
            report.error(root, "only an aircraft of JSBSim, an <fdm_config>, can be converted so");
        }
        let has_errors = report.has_errors();
        let compiled =
            if has_errors { None } else { self.compile_aircraft(&document, &mut report) };
        let report = report.finish(self.is_strict)?;
        // Without a result there is an error in the report.
        let failed = |report: &Report| LoadError { report: report.clone() };
        let compiled = compiled.ok_or_else(|| failed(&report))?;
        if let Err(problem) = memory::reserve_copy_of(self.files, &document) {
            let mut report = report;
            report.error(root, problem);
            return Err(LoadError { report });
        }
        let model = jsbsim::convert::to_mujoco(&document, &compiled, new);
        let text = model.converted(form).swap_remove(0).text;
        Ok((WrittenFile { path: new.to_owned(), text }, report))
    }

    fn compile_aircraft(
        &self,
        document: &Document,
        report: &mut Report,
    ) -> Option<jsbsim::Compiled> {
        if let Err((element, problem)) = jsbsim::files::reserve(document.root(), self.files) {
            report.error(element, problem);
            return None;
        }
        let start = match self.start {
            Some(name) => Some((name, jsbsim::files::start(document, name, self.files, report)?)),
            None => None,
        };
        let start = start.as_ref().map(|(name, file)| (*name, file));
        Some(jsbsim::compile(document, start, self.files, report))
    }

    fn document_of(&self, path: &Path, report: &mut Report) -> Option<Document> {
        let Some(path) = path.to_str() else {
            let place = Place::whole_file(&path.to_string_lossy());
            report.add(Message::error(place, "the path is not valid Unicode"));
            return None;
        };
        include::read_file(path, self.files, report)
    }

    fn finish(&self, document: Option<Document>, mut report: Report) -> Result<Loaded, LoadError> {
        let main = document.as_ref().map(|document| document.root().place().clone());
        let compiled = document.and_then(|document| {
            let (builder, scene) = self.compile(&document, &mut report)?;
            Some((document, builder, scene))
        });
        let refused = |problem, warnings: &Report| {
            let mut report = warnings.clone();
            let place = main.clone().unwrap_or_else(|| Place::whole_file(""));
            report.add(Message::error(place, problem));
            LoadError { report }
        };
        let warnings = report.finish(self.is_strict)?;
        // Without a result there is an error in the report.
        let failed = || LoadError { report: warnings.clone() };
        let (document, builder, scene) = compiled.ok_or_else(failed)?;
        memory::reserve_build(self.files, &builder).map_err(|text| refused(text, &warnings))?;
        let model = builder.build().map_err(|_| failed())?;
        memory::reserve_copy(self.files, &model).map_err(|text| refused(text, &warnings))?;
        Ok(Loaded { model, builder, scene, document, warnings })
    }

    fn compile(&self, document: &Document, report: &mut Report) -> Option<(ModelBuilder, Scene)> {
        let root = document.root();
        let document = match root.name() {
            "mujoco" => {
                // What is missing in a file that cannot be read would be reported
                // in many places, so the second stage waits for the first.
                let is_complete = !report.has_errors();
                check::check(root, &MUJOCO, report);
                if !is_complete {
                    return None;
                }
                document
            }
            "robot" => {
                let converted = urdf::to_mujoco(document, self.files, report)?;
                return Some(compile::compile(&converted, self.files, report));
            }
            "fdm_config" => {
                if report.has_errors() {
                    return None;
                }
                let compiled = self.compile_aircraft(document, report)?;
                return Some((compiled.builder, compiled.scene));
            }
            _ => {
                check::wrong_root(root, report);
                return None;
            }
        };
        Some(compile::compile(document, self.files, report))
    }
}

/// Loads a file from the disk. [`Loader`] has more settings.
///
/// # Errors
///
/// Lists everything that is wrong with the file.
pub fn load_file(path: impl AsRef<Path>) -> Result<Loaded, LoadError> {
    Loader::new().load_file(path)
}
