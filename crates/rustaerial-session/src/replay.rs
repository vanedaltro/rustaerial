//! Reads recordings again.

use std::collections::HashSet;
use std::fs::File;
use std::io::{BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use parquet::basic::Type as Kind;
use parquet::column::reader::{ColumnReader, ColumnReaderImpl};
use parquet::data_type::{DataType, DoubleType, Int64Type};
use parquet::errors::ParquetError;
use parquet::file::reader::{FileReader, SerializedFileReader};
use rustaerial::model::{BatchState, Quantity};
use serde::{Deserialize, Serialize};

use crate::history::{Columns, Moment, numbers_of};
use crate::record::{column_name, format_of};
use crate::values::{Selected, Source};
use crate::{History, RecordFormat, Session, SessionError};

/// What to read again.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplayRequest {
    /// The file.
    pub path: PathBuf,
    /// Its form. Without one, the end of its name tells: `.csv` or `.parquet`.
    #[serde(default)]
    pub format: Option<RecordFormat>,
    /// Which copy to look at. Without one, the first that the file has.
    #[serde(default)]
    pub copy: Option<usize>,
    /// About how many bytes the result may need. A longer recording is read more coarsely.
    pub memory: usize,
}

/// A recording that was read.
#[derive(Clone, Debug)]
pub struct Replay {
    /// Its rows, as moments.
    pub history: History,
    /// The copy that it shows.
    pub copy: usize,
    /// How many rows the file has of this copy. The history has fewer if there was not
    /// enough memory for all.
    pub rows: u64,
    /// What cannot be shown as it was, for people.
    pub warnings: Vec<String>,
}

/// Longer lines are no recording.
const LONGEST_LINE: u64 = 1 << 24;
/// So many rows of a Parquet file are read at once.
const ROWS: usize = 1024;

impl Session {
    /// Reads a recording of this model, so that it can be looked at like a run. The session
    /// itself stays as it is.
    ///
    /// Values that the file does not have cannot be read from the moments. Where a joint is
    /// missing, it is drawn as at the start, and a warning says so.
    ///
    /// # Errors
    ///
    /// When the file cannot be read, is no recording, or has nothing of this model.
    pub fn read_recording(&self, request: &ReplayRequest) -> Result<Replay, SessionError> {
        let path = &request.path;
        let wrong = |problem: String| SessionError::Recording { path: path.clone(), problem };
        let format = match request.format {
            Some(format) => format,
            None => format_of(path)?,
        };
        let file = File::open(path).map_err(|error| wrong(error.to_string()))?;
        match format {
            RecordFormat::Csv => self.read_csv(file, request),
            RecordFormat::Parquet => self.read_parquet(file, request),
        }
        .map_err(|error| error.into_error(path))
    }

    fn read_csv(&self, file: File, request: &ReplayRequest) -> Result<Replay, Wrong> {
        let mut file = BufReader::with_capacity(1 << 16, file);
        let mut line = String::new();
        let mut next = |line: &mut String| -> Result<bool, Wrong> {
            line.clear();
            let read = file.by_ref().take(LONGEST_LINE).read_line(line);
            let length = read.map_err(|error| Wrong::File(error.to_string()))?;
            Ok(length > 0)
        };
        next(&mut line)?;
        let names = names_of(line.trim_end_matches(['\n', '\r']));
        let mut rows = Rows::new(self, &names, request)?;
        let mut numbers = Vec::with_capacity(names.len());
        let mut number = 1;
        while next(&mut line)? {
            number += 1;
            let text = line.trim_end_matches(['\n', '\r']);
            numbers.clear();
            let mut wrong = None;
            for cell in text.split(',') {
                match cell.parse::<f64>() {
                    Ok(cell) => numbers.push(cell),
                    Err(_) => wrong = wrong.or(Some(cell)),
                }
            }
            if wrong.is_none() && numbers.len() == names.len() {
                rows.add(&numbers).map_err(|problem| Wrong::Row(number, problem))?;
            } else if line.ends_with('\n') {
                let problem = match wrong {
                    Some(cell) => format!("'{}' is no number", shorter(cell)),
                    None => format!("it has {} numbers, not {}", numbers.len(), names.len()),
                };
                return Err(Wrong::Row(number, problem));
            } else {
                // The program that wrote it was stopped in the middle.
                rows.warnings.push("the last line is not complete and is left out".into());
            }
        }
        rows.finish()
    }

    fn read_parquet(&self, file: File, request: &ReplayRequest) -> Result<Replay, Wrong> {
        let file = SerializedFileReader::new(file)?;
        let columns = file.metadata().file_metadata().schema_descr_ptr();
        let names: Vec<String> =
            columns.columns().iter().map(|column| column.name().to_owned()).collect();
        let kinds = columns.columns().iter().map(|column| column.physical_type());
        // The second is the number of the copy.
        let is_ours = |(index, kind): (usize, Kind)| match index {
            1 => kind == Kind::INT64,
            _ => kind == Kind::DOUBLE,
        };
        if !kinds.enumerate().all(is_ours) {
            return Err(Wrong::File("it is no recording: its columns have other types".into()));
        }
        let mut rows = Rows::new(self, &names, request)?;
        let mut numbers = vec![0.0; names.len()];
        let mut line = 0;
        for group in 0..file.num_row_groups() {
            let group = file.get_row_group(group)?;
            let mut readers = Vec::with_capacity(names.len());
            for column in 0..names.len() {
                readers.push(group.get_column_reader(column)?);
            }
            loop {
                // Column by column, some rows of each.
                let mut table = Vec::with_capacity(names.len());
                for reader in &mut readers {
                    table.push(match reader {
                        ColumnReader::DoubleColumnReader(reader) => some::<DoubleType>(reader)?,
                        ColumnReader::Int64ColumnReader(reader) => copies(reader)?,
                        _ => return Err(Wrong::File("it is no recording".into())),
                    });
                }
                let count = table[0].len();
                if table.iter().any(|column| column.len() != count) {
                    return Err(Wrong::File("its columns are not equally long".into()));
                }
                if count == 0 {
                    break;
                }
                for row in 0..count {
                    line += 1;
                    for (number, column) in numbers.iter_mut().zip(&table) {
                        *number = column[row];
                    }
                    rows.add(&numbers).map_err(|problem| Wrong::Row(line, problem))?;
                }
            }
        }
        rows.finish()
    }
}

/// The next numbers of a column, or none at its end.
fn some<D: DataType>(reader: &mut ColumnReaderImpl<D>) -> Result<Vec<D::T>, Wrong> {
    let mut numbers = Vec::new();
    while numbers.len() < ROWS {
        let (read, ..) = reader.read_records(ROWS - numbers.len(), None, None, &mut numbers)?;
        if read == 0 {
            break;
        }
    }
    Ok(numbers)
}

#[allow(clippy::cast_precision_loss, reason = "there are at most 2^32")]
fn copies(reader: &mut ColumnReaderImpl<Int64Type>) -> Result<Vec<f64>, Wrong> {
    Ok(some(reader)?.into_iter().map(|copy| copy as f64).collect())
}

/// Why a file is no recording of this model.
enum Wrong {
    File(String),
    /// The number of the line or row, from 1.
    Row(u64, String),
    Other(SessionError),
}

impl From<ParquetError> for Wrong {
    fn from(error: ParquetError) -> Self {
        Self::File(format!("it is damaged or no Parquet file: {error}"))
    }
}

impl Wrong {
    fn into_error(self, path: &Path) -> SessionError {
        let problem = match self {
            Self::Other(error) => return error,
            Self::File(problem) => problem,
            Self::Row(row, problem) => format!("line {row}: {problem}"),
        };
        SessionError::Recording { path: path.to_owned(), problem }
    }
}

/// Makes moments of rows.
struct Rows<'s> {
    session: &'s Session,
    columns: Arc<Columns>,
    /// Where the numbers of the columns are in a row.
    places: Vec<usize>,
    /// The places of a row whose numbers belong to the state, and where they go.
    slots: Vec<(usize, usize)>,
    /// The state at the start, for all that the file does not have.
    start: Vec<f64>,
    copy: Option<usize>,
    /// Those that the file has.
    copies: HashSet<usize>,
    history: History,
    /// The last row, if it is not in the history.
    waiting: Option<Moment>,
    last_time: f64,
    count: u64,
    warnings: Vec<String>,
}

impl<'s> Rows<'s> {
    fn new(session: &'s Session, names: &[String], request: &ReplayRequest) -> Result<Self, Wrong> {
        if names.len() < 2 || names[0] != "time [s]" || names[1] != "copy" {
            let problem = "it is no recording: the first columns must be 'time [s]' and 'copy'";
            return Err(Wrong::File(problem.into()));
        }
        let values = &session.values;
        let (mut selected, mut places, mut slots) = (Vec::new(), Vec::new(), Vec::new());
        let (mut unknown, mut warnings) = (Vec::new(), Vec::new());
        let mut firsts = [0; Quantity::COUNT];
        let mut first = 0;
        for (place, quantity) in firsts.iter_mut().zip(Quantity::ALL) {
            *place = first;
            first += quantity.size(session.model());
        }
        let mut known_positions = HashSet::new();
        for (place, name) in names.iter().enumerate().skip(2) {
            let path = name.rsplit_once(" [").map_or(&name[..], |(path, _)| path);
            let Some(column) = find(session, path) else {
                unknown.push(path);
                continue;
            };
            let expected = column_name(values, column);
            if expected != *name {
                // For example meters where the model now has radians.
                warnings.push(format!("'{name}' is left out: the model has '{expected}'"));
                continue;
            }
            if let Source::State { slots: own, .. } = values.entry(column).source {
                let slot = own.first + column.component.unwrap_or(0);
                slots.push((place, firsts[own.quantity as usize] + slot));
                if own.quantity == Quantity::Positions {
                    known_positions.insert(slot);
                }
            }
            selected.push(column);
            places.push(place);
        }
        if selected.is_empty() {
            let problem = match unknown.first() {
                Some(path) => format!(
                    "it is a recording of another model: this one has no '{path}', nor anything \
                     else that the file has"
                ),
                None => "it has no values".into(),
            };
            return Err(Wrong::File(problem));
        }
        if !unknown.is_empty() {
            warnings.push(format!("the model does not have {}", list(&unknown)));
        }
        let model = session.model();
        let still: Vec<&str> = (1..model.bodies().len())
            .filter(|&body| {
                let mut positions = model.bodies()[body].positions.clone();
                positions.any(|position| !known_positions.contains(&position))
            })
            .map(|body| model.body_name(body))
            .collect();
        if !still.is_empty() {
            warnings.push(format!(
                "the recording does not say where {} is, so it is shown as at the start",
                list(&still)
            ));
        }
        let start = session.start.simulation(model).map_err(Wrong::Other)?;
        let states: &BatchState<f64> = start.states();
        Ok(Self {
            session,
            columns: Arc::new(Columns { selected }),
            places,
            slots,
            start: states.copy(0).as_ref().map_or_default(numbers_of),
            copy: request.copy,
            copies: HashSet::new(),
            history: History::new(request.memory),
            waiting: None,
            last_time: f64::NEG_INFINITY,
            count: 0,
            warnings,
        })
    }

    /// Takes a row of the file.
    fn add(&mut self, row: &[f64]) -> Result<(), String> {
        let (time, copy) = (row[0], row[1]);
        #[allow(
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss,
            reason = "the largest that is allowed fits"
        )]
        let copy = if copy >= 0.0 && copy.fract() == 0.0 && copy < f64::from(u32::MAX) {
            copy as usize
        } else {
            return Err(format!("{copy} is no number of a copy"));
        };
        self.copies.insert(copy);
        if *self.copy.get_or_insert(copy) != copy {
            return Ok(());
        }
        if !time.is_finite() || time <= self.last_time {
            return Err(format!("the time {time} s does not come after {} s", self.last_time));
        }
        self.last_time = time;
        let index = self.count;
        self.count += 1;
        let mut numbers = Vec::with_capacity(self.start.len() + self.places.len());
        numbers.extend_from_slice(&self.start);
        for &(place, slot) in &self.slots {
            numbers[slot] = row[place];
        }
        numbers.extend(self.places.iter().map(|&place| row[place]));
        let about = (time, index, self.session.start.seed);
        let moment =
            Moment::new(&self.session.era, about, numbers, Some(Arc::clone(&self.columns)));
        // The same distances for new moments as for those that are left.
        if index.is_multiple_of(1 << self.history.thinned().min(62)) {
            self.history.add(moment);
            self.waiting = None;
        } else {
            self.waiting = Some(moment);
        }
        Ok(())
    }

    fn finish(mut self) -> Result<Replay, Wrong> {
        if let Some(last) = self.waiting.take() {
            self.history.add(last);
        }
        let Some(copy) = self.copy.filter(|_| self.count > 0) else {
            let mut copies: Vec<String> = self.copies.iter().map(usize::to_string).collect();
            copies.sort_unstable();
            return Err(Wrong::File(match copies.len() {
                0 => "it has no rows".into(),
                _ => format!("it does not have this copy, only {}", copies.join(", ")),
            }));
        };
        let (history, rows, warnings) = (self.history, self.count, self.warnings);
        Ok(Replay { history, copy, rows, warnings })
    }
}

/// The single number with this path.
fn find(session: &Session, path: &str) -> Option<Selected> {
    let selected = session.values.find(path).ok()?;
    let is_single = session.values.entry(selected).info.components.is_empty();
    (is_single || selected.component.is_some()).then_some(selected)
}

/// The first few names.
fn list(names: &[&str]) -> String {
    const MOST: usize = 3;
    let shown: Vec<String> = names.iter().take(MOST).map(|name| format!("'{name}'")).collect();
    match names.len().saturating_sub(MOST) {
        0 => shown.join(", "),
        more => format!("{} and {more} more", shown.join(", ")),
    }
}

fn shorter(text: &str) -> String {
    const MOST: usize = 40;
    match text.char_indices().nth(MOST) {
        Some((end, _)) => format!("{}...", &text[..end]),
        None => text.to_owned(),
    }
}

/// The cells of the first line, as in RFC 4180.
fn names_of(line: &str) -> Vec<String> {
    let mut names = vec![String::new()];
    let mut is_quoted = false;
    let mut letters = line.chars().peekable();
    while let Some(letter) = letters.next() {
        let Some(name) = names.last_mut() else { break };
        match letter {
            '"' if is_quoted && letters.peek() == Some(&'"') => {
                letters.next();
                name.push('"');
            }
            '"' => is_quoted = !is_quoted,
            ',' if !is_quoted => names.push(String::new()),
            _ => name.push(letter),
        }
    }
    names
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quoted_names_are_whole() {
        assert_eq!(
            names_of("time [s],copy,\"a,b\",\"a\"\"b\""),
            ["time [s]", "copy", "a,b", "a\"b"]
        );
        assert_eq!(names_of(""), [""]);
    }
}
