//! Finds the coefficients that a `table` element names.

use std::collections::HashMap;
use std::rc::Rc;

use rustaerial_model::{CoefficientSpec, RotorSpec};

use super::curves::{self, Coefficient, Curves};
use super::table::SPEED;
use crate::document::Element;
use crate::files::{Files, why_missing};
use crate::memory::{self, reserve};
use crate::paths;
use crate::report::Report;

/// How many rows all files may have together, and how many points all rotors. Many
/// rotors can use the same large table, and each gets its own copy.
const MAX_ROWS: usize = 1 << 22;

/// The files with tables that were read so far.
#[derive(Default)]
pub(super) struct Tables {
    /// By path. `None` if a file is missing or wrong.
    files: HashMap<String, Option<Rc<Vec<Curves>>>>,
    rows: usize,
    /// How many points all rotors have so far.
    points: usize,
}

impl Tables {
    /// Pairs of advance ratio and coefficient. `speed` is what the element asks for,
    /// in rad/s. What is wrong is reported, and the result is then `None`. So it is
    /// when there is no room.
    pub(super) fn points(
        &mut self,
        table: Element<'_>,
        coefficient: Coefficient,
        speed: Option<f64>,
        files: &dyn Files,
        report: &mut Report,
    ) -> Option<Vec<[f64; 2]>> {
        // An empty one is reported already.
        let file = table.value("file").map(str::trim).filter(|file| !file.is_empty())?;
        let path = paths::join(paths::folder(&table.place().file), file);
        let curves = self.read(table, &path, files, report)?;
        let curves = match choose(&curves, speed) {
            Ok(curves) => curves,
            Err(problem) => {
                report.error_at(table, SPEED, format!("the file '{path}' {problem}"));
                return None;
            }
        };
        if !curves.has(coefficient) {
            let name = if coefficient == Coefficient::Thrust { "CT" } else { "CP" };
            report.error_at(table, "file", format!("the file '{path}' has no column '{name}'"));
            return None;
        }
        self.count(curves.len(), table, report).then(|| curves.points(coefficient))
    }

    /// Counts the points of one more copy of a rotor, and says whether there is room
    /// for them.
    pub(super) fn count_copy(
        &mut self,
        rotor: &RotorSpec,
        element: Element<'_>,
        report: &mut Report,
    ) -> bool {
        let points = [&rotor.thrust, &rotor.power].map(|coefficient| match coefficient {
            CoefficientSpec::Table(points) => points.len(),
            CoefficientSpec::Constant(_) => 0,
        });
        self.count(points.iter().sum(), element, report)
    }

    /// Without room, nothing may be copied any more: a small file can ask for the same
    /// large table many thousand times.
    fn count(&mut self, points: usize, element: Element<'_>, report: &mut Report) -> bool {
        let had_room = self.points <= MAX_ROWS;
        self.points = self.points.saturating_add(points);
        let has_room = self.points <= MAX_ROWS;
        // Once is enough.
        if had_room && !has_room {
            let text = format!("the tables of all rotors have more than {MAX_ROWS} rows");
            report.error(element, text);
        }
        has_room
    }

    fn read(
        &mut self,
        table: Element<'_>,
        path: &str,
        files: &dyn Files,
        report: &mut Report,
    ) -> Option<Rc<Vec<Curves>>> {
        if let Some(known) = self.files.get(path) {
            // Each element that names a missing file is told so.
            if known.is_none() && !files.exists(path) {
                report.error_at(table, "file", why_missing(files, path));
            }
            return known.clone();
        }
        let content = match files.read(path) {
            Ok(content) => match reserve(files, content.len(), memory::TABLE) {
                Ok(()) => Some(content),
                Err(problem) => {
                    report.error_at(table, "file", problem);
                    None
                }
            },
            Err(error) => {
                let text = if files.exists(path) {
                    format!("the file '{path}' cannot be read: {error}")
                } else {
                    why_missing(files, path)
                };
                report.error_at(table, "file", text);
                None
            }
        };
        let found =
            content.and_then(|content| curves::parse(&content, path, MAX_ROWS - self.rows, report));
        self.rows += found.iter().flatten().map(Curves::len).sum::<usize>();
        let found = found.map(Rc::new);
        self.files.insert(path.to_owned(), found.clone());
        found
    }
}

/// The table for a speed in rad/s, of those of a file, which are sorted by speed. The
/// error completes the sentence "the file ...".
fn choose(tables: &[Curves], speed: Option<f64>) -> Result<&Curves, String> {
    let (Some(first), Some(last)) = (tables.first(), tables.last()) else {
        return Err("has no tables".into());
    };
    let Some(speed) = speed else {
        return match (tables, first.rpm, last.rpm) {
            ([only], ..) => Ok(only),
            (_, Some(least), Some(most)) => Err(format!(
                "has {} tables, from {least} to {most} rpm; say with 'speed' which one to use",
                tables.len()
            )),
            _ => Err("has several tables without a speed".into()),
        };
    };
    let (Some(least), Some(most)) = (first.rpm, last.rpm) else {
        return Err("does not say for which speed it is, so 'speed' has no meaning".into());
    };
    // Many rotors can use a file with many tables, so not all are looked at.
    let after = tables.partition_point(|table| table.speed() < Some(speed));
    let is_first = after == 0 && first.speed() != Some(speed);
    let Some(next) = tables.get(after).filter(|_| !is_first) else {
        return Err(format!("has tables only from {least} to {most} rpm"));
    };
    let distance = |table: &Curves| table.speed().map(|own| (own - speed).abs());
    let before = after.checked_sub(1).and_then(|before| tables.get(before));
    Ok(before.filter(|before| distance(before) <= distance(next)).unwrap_or(next))
}
