//! Models of CAD files.

use std::path::PathBuf;

use rustaerial_cad::{
    AxesSettings, BatterySettings, CadError, MotorSettings, Note, Plan, Settings, Source,
    Suggestion, Unit, UnitChoice, Watch, draft, plan, read, suggest,
};
use serde::{Deserialize, Serialize};

use crate::{LoadRequest, Problem, Session, SessionError};

/// Which CAD file to import, and what is known about the vehicle.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImportRequest {
    /// The CAD file, or the settings of an earlier import.
    pub file: PathBuf,
    /// The folder for the model. Without one nothing is written, and the summary shows what
    /// the file has.
    pub output: Option<PathBuf>,
    /// Whether files that are there are replaced.
    pub overwrite: bool,
    /// Whether all guesses count. Otherwise only those do that the settings confirm.
    pub accept: bool,
    /// The unit of length, instead of that in the file or the settings.
    pub unit: Option<Unit>,
    /// What the model is called, instead of that in the settings.
    pub name: Option<String>,
    /// The mass of the whole vehicle in kg, instead of that in the settings.
    pub weighed: Option<f64>,
    /// The density in kg/m³ of parts without one, instead of that in the settings.
    pub density: Option<f64>,
    /// The battery, instead of that in the settings.
    pub battery: Option<BatterySettings>,
    /// The motor of each rotor, instead of that in the settings.
    pub motor: Option<MotorSettings>,
}

impl ImportRequest {
    /// Shows what a file has.
    pub fn file(path: impl Into<PathBuf>) -> Self {
        Self { file: path.into(), ..Self::default() }
    }
}

/// A part of a CAD file.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ImportPart {
    /// Its name behind those of the parts that it is in.
    pub path: String,
    /// The sides of the box around its shape in m, along the axes of the part itself.
    pub size: Option<[f64; 3]>,
    /// Its volume in m³. `None` for a part without a shape or with an open one.
    pub volume: Option<f64>,
    /// Its mass in kg in the model, without the parts in it.
    pub mass: Option<f64>,
}

/// What the model has. In the vehicle, x points forward, y to the left and z up.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ImportedVehicle {
    /// What it is called.
    pub name: String,
    /// The mass of everything in kg.
    pub mass: f64,
    /// The sides of the box around it in m.
    pub size: Option<[f64; 3]>,
    /// The centre of mass of everything in m.
    pub center: [f64; 3],
    /// How far that is in front of the middle of the rotors and to the left of it, in m.
    pub balance: Option<[f64; 2]>,
    /// The names of the confirmed rotors.
    pub rotors: Vec<String>,
    /// The names of the confirmed joints.
    pub joints: Vec<String>,
    /// The names of the confirmed sensors.
    pub sensors: Vec<String>,
}

/// How the vehicle seems to lie in the axes of the file.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct AxesGuess {
    /// The axes, as the settings have them.
    pub axes: AxesSettings,
    /// Why.
    pub reason: String,
}

/// The files of a model.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct MadeModel {
    /// The model file.
    pub path: PathBuf,
    /// The settings with which the import can be repeated.
    pub settings: PathBuf,
    /// All files that belong to it, with these two.
    pub files: Vec<PathBuf>,
    /// The control value of each rotor with which it hovers, if one for all does that.
    pub hover_control: Option<f64>,
}

/// What an import found and made.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct ImportSummary {
    /// The CAD file.
    pub file: PathBuf,
    /// Its parts.
    pub parts: Vec<ImportPart>,
    /// All settings, with every guess. Those with `confirmed` as false have no effect.
    pub settings: Settings,
    /// How the vehicle seems to lie, if the settings do not say it and it is not the usual
    /// way. It has no effect either.
    pub axes: Option<AxesGuess>,
    /// What the model has.
    pub vehicle: Option<ImportedVehicle>,
    /// What has to be decided before a model can be made.
    pub missing: Option<String>,
    /// The files, if some were asked for.
    pub model: Option<MadeModel>,
    /// What was assumed or left out.
    pub warnings: Vec<Problem>,
}

/// Reads a CAD file, looks for what it does not say, and makes a model of it if there is an
/// output. The same file and settings always give the same model.
///
/// # Errors
///
/// [`SessionError::Model`] if the file or its settings cannot be used, or something has to be
/// decided before there can be a model, [`SessionError::File`] if files are in the way or
/// cannot be written, and [`SessionError::Request`] for numbers that make no sense.
pub fn import_cad(request: &ImportRequest) -> Result<ImportSummary, SessionError> {
    let model_error = |error: CadError| SessionError::Model(vec![Problem::from(&error)]);
    let Source { path, mut settings } = Source::open(&request.file).map_err(model_error)?;
    change(&mut settings, request);
    settings.check().map_err(|error| SessionError::Request(error.problem))?;

    let watch = Watch::default();
    let assembly = read(&path, &settings, &watch).map_err(model_error)?;
    if request.accept {
        settings.accept(&assembly);
    }
    let mut axes = None;
    for suggestion in suggest(&assembly, &settings) {
        match suggestion {
            Suggestion::Axes(own, reason) => axes = Some(AxesGuess { axes: own, reason }),
            other => _ = settings.add(other),
        }
    }

    let made = match &request.output {
        // Nobody sees the shapes for contact, which take the longest.
        None => draft(&assembly, &settings),
        Some(_) => Ok(plan(&assembly, &settings).map_err(model_error)?),
    };
    let mut warnings: Vec<Problem> = match &made {
        Ok(plan) => plan.notes.iter().map(|note| problem(note, &assembly.file)).collect(),
        Err(_) => assembly.notes.iter().map(|note| problem(note, &assembly.file)).collect(),
    };
    let mut model = None;
    if let (Some(folder), Ok(plan)) = (&request.output, &made) {
        let files = plan.files().and_then(|files| files.with_settings(&settings, &path, folder));
        let files = files.map_err(model_error)?;
        let file_error = |error: CadError| SessionError::File {
            path: PathBuf::from(&error.file),
            problem: CadError { file: String::new(), ..error }.to_string(),
        };
        let main = files.save(folder, request.overwrite).map_err(file_error)?;
        let session = Session::load(&LoadRequest::file(&main))?;
        warnings.extend_from_slice(session.warnings());
        let files: Vec<PathBuf> = files.files.iter().map(|file| folder.join(&file.path)).collect();
        let hover_control = session.hover_control()?;
        let settings = files.last().cloned().unwrap_or_default();
        model = Some(MadeModel { path: main, settings, files, hover_control });
    }

    let (plan, missing) = match made {
        Ok(plan) => (Some(plan), None),
        Err(error) => (None, Some(error.to_string())),
    };
    let parts = assembly.parts.iter().enumerate().map(|(index, part)| {
        let shape = assembly.shape_of(index);
        let bounds = shape.and_then(|shape| Some(shape.surface.as_ref()?.bounds(&HERE)));
        let mass = plan.as_ref().and_then(|plan| plan.part_masses.get(index)).copied();
        ImportPart {
            path: part.path.clone(),
            size: bounds.map(|[low, high]| (high - low).to_array()),
            volume: shape.and_then(|shape| Some(shape.volume?.mass)),
            mass: mass.filter(|mass| *mass > 0.0),
        }
    });
    let parts = parts.collect();
    let vehicle = plan.as_ref().map(vehicle);
    Ok(ImportSummary { file: path, parts, settings, axes, vehicle, missing, model, warnings })
}

const HERE: rustaerial::math::Frame<f64> = rustaerial::math::Frame::IDENTITY;

/// Puts what was asked for in place of what the settings say.
fn change(settings: &mut Settings, request: &ImportRequest) {
    if let Some(length) = request.unit {
        settings.unit = Some(UnitChoice { length, confirmed: true, reason: String::new() });
    }
    if let Some(name) = &request.name {
        settings.name.clone_from(name);
    }
    settings.mass.weighed = request.weighed.or(settings.mass.weighed);
    settings.mass.density = request.density.or(settings.mass.density);
    settings.battery = request.battery.or(settings.battery);
    settings.motor = request.motor.or(settings.motor);
}

fn vehicle(plan: &Plan) -> ImportedVehicle {
    let joints = plan.bodies.iter().filter_map(|body| Some(body.joint.as_ref()?.name.clone()));
    ImportedVehicle {
        name: plan.name.clone(),
        mass: plan.mass(),
        size: plan.bounds().map(|[low, high]| (high - low).to_array()),
        center: plan.center().to_array(),
        balance: plan.balance(),
        rotors: plan.rotors.iter().map(|own| own.name.clone()).collect(),
        joints: joints.collect(),
        sensors: plan.sensors.iter().map(|own| own.name.clone()).collect(),
    }
}

impl From<&CadError> for Problem {
    fn from(error: &CadError) -> Self {
        Self {
            is_error: true,
            file: error.file.clone(),
            line: 0,
            column: 0,
            element: error.part.clone().unwrap_or_default(),
            message: error.problem.clone(),
            suggestion: error.help.clone(),
            text: format!("error: {error}"),
        }
    }
}

fn problem(note: &Note, file: &str) -> Problem {
    Problem {
        is_error: false,
        file: file.to_owned(),
        line: 0,
        column: 0,
        element: note.part.clone().unwrap_or_default(),
        message: note.text.clone(),
        suggestion: None,
        text: format!("warning: {file}: {note}"),
    }
}
