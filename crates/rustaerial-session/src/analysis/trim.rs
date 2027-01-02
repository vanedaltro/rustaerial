//! Steady states.

use std::f64::consts::PI;

use rustaerial::analysis::request::{TrimRequest, Wanted};
use rustaerial::analysis::{Flight, Found, Outcome, Trim, Trimmer};
use serde::Serialize;

use super::start::SavedStart;
use super::{Analysis, failed};
use crate::names::segment;
use crate::{Session, SessionError};

/// A number of a flight, or a control value.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Number {
    /// Its name.
    pub name: String,
    /// The value.
    pub value: f64,
    /// Its unit, empty if it is not known.
    pub unit: String,
    /// `lower` or `upper` if it is at one of its limits.
    pub limit: Option<&'static str>,
}

/// What is left of something that should be zero.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Left {
    /// Its name.
    pub name: String,
    /// What is left.
    pub value: f64,
    /// Its unit.
    pub unit: String,
}

/// What a trim has found.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct TrimSummary {
    /// Whether it is a steady state. Otherwise the numbers are those of the nearest state.
    pub is_steady: bool,
    /// `steady`, `restless`, `touching`, `tied` or `not_found`: see [`Outcome`].
    pub outcome: &'static str,
    /// The same in words. Without a steady state, it names what is in the way.
    pub message: String,
    /// The number that is in the way, if there is no steady state and one alone is.
    pub limiting: Option<String>,
    /// All numbers that were to be found.
    pub numbers: Vec<Number>,
    /// The flight, in full.
    pub flight: Vec<Number>,
    /// The mechanical power that it takes, in W.
    pub power: f64,
    /// What is left of each condition, such as an acceleration.
    pub left: Vec<Left>,
    /// How many more numbers could have been given. Zero if there is only one answer here.
    pub freedom: usize,
    /// Whether nothing better is near, as far as anything is preferred.
    pub is_best: bool,
    /// What a control system remembers and goes on to change.
    pub restless: Vec<String>,
    /// How often the accelerations were computed.
    pub evaluations: usize,
}

/// A trim with the start that it gives.
#[derive(Clone, Debug, PartialEq)]
pub struct Trimmed {
    /// What was found.
    pub summary: TrimSummary,
    /// A start there, for [`Session::begin`] or a file. Controllers of the model for this
    /// vehicle are off in it, so that the control values stay.
    pub start: SavedStart,
}

/// The name of an outcome in results.
pub(super) fn outcome_word(outcome: Outcome) -> &'static str {
    match outcome {
        Outcome::Steady => "steady",
        Outcome::Restless => "restless",
        Outcome::Touching => "touching",
        Outcome::Tied => "tied",
        Outcome::NotFound => "not_found",
    }
}

/// Reads a number of a request as a person types it: `speed=12`, or `angle of attack=-0.1..0.3`
/// for one that is to be found between two limits. With `deg` at the end, it is in degrees.
///
/// # Errors
///
/// When it is not like this.
pub fn wanted_from_text(text: &str) -> Result<(String, Wanted), SessionError> {
    let wrong = || {
        SessionError::Request(format!(
            "'{text}' is not of the form name=number or name=lowest..highest, each with or \
             without 'deg'"
        ))
    };
    let (name, value) = text.rsplit_once('=').ok_or_else(wrong)?;
    let (value, factor) = degrees(value);
    let number = |text: &str| finite(text, factor).ok_or_else(wrong);
    let wanted = match value.split_once("..") {
        Some((lower, upper)) => Wanted::Between(number(lower)?, number(upper)?),
        None => Wanted::Given(number(value)?),
    };
    if name.trim().is_empty() {
        return Err(wrong());
    }
    Ok((name.trim().to_owned(), wanted))
}

/// The text before `deg`, and the factor that makes radians of it.
pub(super) fn degrees(text: &str) -> (&str, f64) {
    match text.trim().strip_suffix("deg") {
        Some(text) => (text, PI / 180.0),
        None => (text, 1.0),
    }
}

pub(super) fn finite(text: &str, factor: f64) -> Option<f64> {
    let number = text.trim().parse::<f64>().ok();
    number.map(|number| number * factor).filter(|number| number.is_finite())
}

impl Session {
    /// Finds a steady state near the present one of copy 0, and the control values for it. The
    /// session stays as it is.
    ///
    /// That there is none is no error: see [`TrimSummary::is_steady`].
    ///
    /// # Errors
    ///
    /// When the request does not fit the model, and when it was told to stop.
    pub fn trim(
        &self,
        request: &TrimRequest,
        analysis: &Analysis<'_>,
    ) -> Result<Trimmed, SessionError> {
        let (trim, found) = self.find(request, analysis)?;
        Ok(Trimmed { summary: self.summary(&trim, &found)?, start: self.start_at(&found.state)? })
    }

    pub(super) fn find(
        &self,
        request: &TrimRequest,
        analysis: &Analysis<'_>,
    ) -> Result<(Trim, Found), SessionError> {
        let (evaluator, state) = self.evaluator(0, analysis)?;
        let trim = request.trim(&evaluator, &state).map_err(|error| failed(&error))?;
        let trimmer = Trimmer::with_evaluator(evaluator, &trim);
        let found = trimmer.and_then(|mut trimmer| trimmer.find(&state));
        Ok((trim, found.map_err(|error| failed(&error))?))
    }

    pub(super) fn summary(&self, trim: &Trim, found: &Found) -> Result<TrimSummary, SessionError> {
        let values = found.flight(trim).map_err(|error| failed(&error))?;
        Ok(TrimSummary {
            is_steady: found.is_steady(),
            outcome: outcome_word(found.outcome),
            message: found.to_string(),
            limiting: found.limiting().map(|value| value.name.clone()),
            numbers: self.numbers(found),
            flight: Flight::NAMES
                .iter()
                .zip(values)
                .map(|(name, value)| Number {
                    name: (*name).to_owned(),
                    value,
                    unit: self.unit_of(name),
                    limit: None,
                })
                .collect(),
            power: found.power,
            left: found
                .left
                .iter()
                .map(|left| Left {
                    name: left.name.clone(),
                    value: left.value,
                    unit: self.unit_of_rest(&left.name),
                })
                .collect(),
            freedom: found.freedom,
            is_best: found.is_best,
            restless: found.restless.clone(),
            evaluations: found.evaluations,
        })
    }

    pub(super) fn numbers(&self, found: &Found) -> Vec<Number> {
        let number = |value: &rustaerial::analysis::Value| Number {
            name: value.name.clone(),
            value: value.value,
            unit: self.unit_of(&value.name),
            limit: value.limit.map(|is_upper| if is_upper { "upper" } else { "lower" }),
        };
        found.unknowns.iter().map(number).collect()
    }

    /// The unit of a number of a request or result.
    pub(super) fn unit_of(&self, name: &str) -> String {
        let of_flight = ["m", "m/s", "rad", "rad", "rad", "rad", "rad", "rad/s", "rad/s"];
        if let Some(place) = Flight::NAMES.iter().position(|own| *own == name) {
            return of_flight[place].to_owned();
        }
        let unit = |path: &str| {
            let selected = self.values.look_up(path)?;
            Some(self.values.entry(selected).info.unit.to_owned())
        };
        let model = self.simulation.model();
        if let Some(joint) = name.strip_prefix("force on joint ") {
            return unit(&format!("joint/{}/applied_force", self.joint_segment(joint)))
                .unwrap_or_default();
        }
        if let Some(joint) = name.strip_prefix("joint ") {
            return unit(&format!("joint/{}/position", self.joint_segment(joint)))
                .unwrap_or_default();
        }
        let actuator = model
            .actuator_named(name)
            .or_else(|| name.strip_prefix("actuator ").and_then(|number| number.parse().ok()));
        if let Some(number) = actuator.filter(|number| *number < model.actuators().len()) {
            let path = format!("actuator/{}/control", segment(model.actuator_name(number), number));
            return unit(&path).unwrap_or_default();
        }
        // A joint also has its name alone, as in requests.
        if let Some(joint) = model.joint_named(name) {
            return unit(&format!("joint/{}/position", segment(name, joint))).unwrap_or_default();
        }
        unit(name).unwrap_or_default()
    }

    /// The part of the path of a joint, whose name or number this is.
    fn joint_segment(&self, name: &str) -> String {
        let model = self.simulation.model();
        let named = (0..model.joints().len()).find(|number| model.joint_name(*number) == name);
        let number = named.or_else(|| name.parse().ok()).unwrap_or(usize::MAX);
        segment(if named.is_some() { name } else { "" }, number)
    }

    /// The unit of what is left.
    fn unit_of_rest(&self, name: &str) -> String {
        if let Some(joint) = name.strip_prefix("acceleration of ") {
            return match self.unit_of(joint) {
                unit if unit.is_empty() => unit,
                unit => format!("{unit}^2").replace("rad^2", "rad/s^2").replace("m^2", "m/s^2"),
            };
        }
        match name {
            "roll acceleration" | "pitch acceleration" | "yaw acceleration" => "rad/s^2".into(),
            _ if name.ends_with(" acceleration") => "m/s^2".into(),
            _ => String::new(),
        }
    }
}
