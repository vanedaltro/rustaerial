//! Steady states over a grid.

use std::fmt::Write;
use std::num::NonZero;
use std::path::PathBuf;
use std::thread::available_parallelism;

use rustaerial::analysis::request::{AxisRequest, SweepRequest};
use rustaerial::analysis::sweep::{Axis, Map};
use serde::Serialize;

use super::trim::{Number, degrees, finite, outcome_word};
use super::{Analysis, FileRequest, failed};
use crate::values::reserve;
use crate::{Session, SessionError};

/// A point of a sweep.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SweepPoint {
    /// Its values, in the order of the axes.
    pub values: Vec<f64>,
    /// Whether it has a steady state.
    pub is_steady: bool,
    /// See [`TrimSummary::outcome`](crate::TrimSummary::outcome).
    pub outcome: &'static str,
    /// `steady`, or what is in the way.
    pub mark: String,
    /// The power that it takes, in W.
    pub power: f64,
    /// What was found.
    pub numbers: Vec<Number>,
}

/// Where steady flight is possible along the last axis.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Stretch {
    /// The values of the other axes.
    pub at: Vec<f64>,
    /// The first value with a steady state.
    pub from: f64,
    /// The last one without a gap in between.
    pub to: f64,
}

/// What a sweep has found.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SweepSummary {
    /// The names of the axes.
    pub axes: Vec<String>,
    /// Their units.
    pub units: Vec<String>,
    /// How many points have a steady state.
    pub steady: usize,
    /// Where they are, for example the corridor of a transition. The true ends are up to one step
    /// of the grid further out.
    pub possible: Vec<Stretch>,
    /// All points. The last axis changes fastest.
    pub points: Vec<SweepPoint>,
    /// The file that was written.
    pub file: Option<PathBuf>,
}

/// The most values that a text may give to an axis.
const MOST_VALUES: usize = 1_000_000;

/// Reads an axis as a person types it: `speed=0..30:31` for 31 values from 0 to 30, or
/// `speed=0,5,12` for these. With `deg` at the end, they are in degrees.
///
/// # Errors
///
/// When it is not like this.
pub fn axis_from_text(text: &str) -> Result<AxisRequest, SessionError> {
    let wrong = || {
        SessionError::Request(format!(
            "'{text}' is not of the form name=first..last:count or name=a,b,c, each with or \
             without 'deg'"
        ))
    };
    let (name, values) = text.rsplit_once('=').ok_or_else(wrong)?;
    let (values, factor) = degrees(values);
    let number = |text: &str| finite(text, factor).ok_or_else(wrong);
    let values = match values.split_once("..") {
        Some((first, rest)) => {
            let (last, count) = rest.split_once(':').ok_or_else(wrong)?;
            let count = count.trim().parse().ok();
            let count =
                count.filter(|count| (1..=MOST_VALUES).contains(count)).ok_or_else(wrong)?;
            Axis::even("", number(first)?, number(last)?, count).values
        }
        None => values.split(',').map(number).collect::<Result<_, _>>()?,
    };
    if name.trim().is_empty() {
        return Err(wrong());
    }
    Ok(AxisRequest { name: name.trim().to_owned(), values })
}

impl Session {
    /// Finds the steady states over a grid. The session stays as it is. It begins with the first
    /// value of each axis and the present state of copy 0. The results do not depend on the number
    /// of threads.
    ///
    /// With a file, all points go into it as CSV.
    ///
    /// # Errors
    ///
    /// When the request does not fit the model, the file cannot be written, or it was told to
    /// stop.
    pub fn sweep(
        &self,
        request: &SweepRequest,
        output: Option<&FileRequest>,
        analysis: &Analysis<'_>,
    ) -> Result<SweepSummary, SessionError> {
        if let Some(file) = output.filter(|file| file.ending() != "csv") {
            let problem = "a sweep goes into a file that ends with .csv";
            return Err(FileRequest::refuse(&file.path, problem));
        }
        let (evaluator, state) = self.evaluator(0, analysis)?;
        let sweep = request.sweep().map_err(|error| failed(&error))?;
        // The map, and the answer.
        reserve(analysis.files, (sweep.bytes(&state) as u64).saturating_mul(2))?;
        let threads =
            self.threads.unwrap_or_else(|| available_parallelism().map_or(1, NonZero::get));
        let map = request.run(&evaluator, threads, &state).map_err(|error| failed(&error))?;
        let mut summary = self.sweep_summary(&map);
        if let Some(file) = output {
            summary.file =
                Some(file.write(csv(&summary).as_bytes(), &self.files_read, analysis.files)?);
        }
        Ok(summary)
    }

    fn sweep_summary(&self, map: &Map) -> SweepSummary {
        let points: Vec<_> = map
            .points()
            .iter()
            .map(|point| SweepPoint {
                values: point.values.clone(),
                is_steady: point.found.is_steady(),
                outcome: outcome_word(point.found.outcome),
                mark: point.mark().to_string(),
                power: point.found.power,
                numbers: self.numbers(&point.found),
            })
            .collect();
        let axes: Vec<_> = map.axes().iter().map(|axis| axis.name.clone()).collect();
        let last = axes.len() - 1;
        let mut possible = Vec::new();
        let length = map.axes()[last].values.len();
        for (number, row) in map.points().chunks(length).enumerate() {
            let mut indices = vec![0; axes.len()];
            let mut rest = number;
            for (index, axis) in indices.iter_mut().zip(map.axes()).take(last).rev() {
                *index = rest % axis.values.len();
                rest /= axis.values.len();
            }
            possible.extend(map.possible(last, &indices).into_iter().map(|[from, to]| Stretch {
                at: row[0].values[..last].to_vec(),
                from,
                to,
            }));
        }
        SweepSummary {
            units: axes.iter().map(|name| self.unit_of(name)).collect(),
            axes,
            steady: points.iter().filter(|point| point.is_steady).count(),
            possible,
            points,
            file: None,
        }
    }
}

/// A line for each point. A number that not all points have, such as an integral that is idle
/// at some, is empty there.
fn csv(summary: &SweepSummary) -> String {
    let word = |text: &str| {
        let needs_quotes = text.contains([',', '"', '\n', '\r']);
        if needs_quotes { format!("\"{}\"", text.replace('"', "\"\"")) } else { text.to_owned() }
    };
    let head = |name: &str, unit: &str| {
        word(&if unit.is_empty() { name.to_owned() } else { format!("{name} [{unit}]") })
    };
    let mut names: Vec<(&str, &str)> = Vec::new();
    for number in summary.points.iter().flat_map(|point| &point.numbers) {
        if !names.iter().any(|(name, _)| *name == number.name) {
            names.push((&number.name, &number.unit));
        }
    }
    let axes = summary.axes.iter().zip(&summary.units).map(|(name, unit)| head(name, unit));
    let mut columns: Vec<_> = axes.collect();
    columns.extend(["result".to_owned(), head("power", "W")]);
    columns.extend(names.iter().map(|(name, unit)| head(name, unit)));
    let mut text = columns.join(",") + "\n";
    for point in &summary.points {
        for value in &point.values {
            let _ = write!(text, "{value},");
        }
        let _ = write!(text, "{},{}", word(&point.mark), point.power);
        for (name, _) in &names {
            text.push(',');
            if let Some(number) = point.numbers.iter().find(|number| number.name == *name) {
                let _ = write!(text, "{}", number.value);
            }
        }
        text.push('\n');
    }
    text
}
