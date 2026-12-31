//! A recording that stays in memory.

use std::path::{Path, PathBuf};

use rustaerial::format::{Disk, Files};
use serde::{Deserialize, Serialize};

use super::{RecordFormat, RecordRate, RecordingSummary, Sink, format_of, recording_error};
use crate::names::{is_chosen, nearest};
use crate::{Length, Session, SessionError, Storage};

/// What to keep in memory.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TableRequest {
    /// Paths and patterns, as for a [`RecordRequest`](super::RecordRequest).
    #[serde(default)]
    pub values: Vec<String>,
    /// How often there is a row. Without it, [the usual rate](RecordRate::usual). If the memory
    /// is full then, every second row is given up, and from then on they are twice as far
    /// apart.
    #[serde(default)]
    pub rate: Option<RecordRate>,
    /// How far the next run goes. With a `rate`, all of its rows must fit, and those of a longer
    /// run are left out.
    pub length: Length,
    /// The most bytes for the numbers.
    pub memory: usize,
}

/// A column of a [`Table`].
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct TableColumn {
    /// The path of the value or component, `time` or `copy`.
    pub path: String,
    /// Its unit, as in [`ValueInfo::unit`](crate::ValueInfo::unit).
    pub unit: &'static str,
}

/// The rows of a run. They have the numbers that a file would have, to the last bit.
#[derive(Clone, Debug)]
pub struct Table {
    columns: Vec<TableColumn>,
    /// The names of the columns in a file.
    names: Vec<String>,
    /// Row by row.
    numbers: Vec<f64>,
    /// No more numbers than this.
    most: usize,
    every: u64,
    /// Whether rows can be given up to make room.
    is_free: bool,
    /// Whether that has happened.
    is_thinned: bool,
    /// The files of the model, which are never replaced.
    model: Vec<PathBuf>,
}

impl Session {
    /// Begins to keep rows in memory, as [`start_recording`](Self::start_recording) does it
    /// with a file, until [`finish_table`](Self::finish_table).
    ///
    /// # Errors
    ///
    /// When a value has no curve, the rate does not fit the steps, the rows need more memory
    /// than allowed, or another recording is open.
    pub fn start_table(&mut self, request: &TableRequest) -> Result<(), SessionError> {
        self.start_table_with(request, &Disk)
    }

    /// The same, but [`Files::reserve`] is asked again and again whether to go on: many
    /// patterns take their time in a large model.
    ///
    /// # Errors
    ///
    /// As for [`start_table`](Self::start_table), and when `files` says no.
    pub fn start_table_with(
        &mut self,
        request: &TableRequest,
        files: &dyn Files,
    ) -> Result<(), SessionError> {
        self.check_no_recording()?;
        let timestep = self.simulation.model().options().timestep;
        let steps = self.steps_of(request.length)?;
        let chosen = self.columns_of(&request.values, files)?;
        let copies = self.simulation.states().copies();
        let width = chosen.len() + 2;
        let rate = request.rate.unwrap_or_else(|| RecordRate::usual(timestep));
        let every = super::steps_between(rate, timestep)?;
        let bytes = |times: u64| {
            // Nobody has memory for more than a `usize` can count.
            let rows = usize::try_from(times).unwrap_or(usize::MAX).saturating_mul(copies);
            rows.saturating_mul(width).saturating_mul(size_of::<f64>())
        };
        let times = (steps / every).saturating_add(1);
        let is_free = request.rate.is_none();
        // Every second one can only be given up if there are two.
        let fewest = if is_free { times.min(2) } else { times };
        if bytes(fewest) > request.memory {
            return Err(SessionError::Request(format!(
                "{fewest} rows of {width} numbers for each of {copies} copies need {} kB, and only {} \
                 kB are allowed: choose fewer values, a lower rate or a shorter run",
                bytes(fewest).div_ceil(1000),
                request.memory / 1000,
            )));
        }
        let most = bytes(times).min(request.memory) / size_of::<f64>();
        let mut numbers = Vec::new();
        let reserved = numbers.try_reserve_exact(most);
        reserved.map_err(|error| SessionError::Engine(error.to_string()))?;
        let own = chosen.iter().map(|&(selected, _)| TableColumn {
            path: self.values.path(selected),
            unit: self.values.entry(selected).info.unit,
        });
        let first = [("time", "s"), ("copy", "1")];
        let first = first.map(|(path, unit)| TableColumn { path: path.into(), unit });
        let table = Table {
            columns: first.into_iter().chain(own).collect(),
            names: self.names_of(&chosen),
            numbers,
            most,
            every,
            is_free,
            is_thinned: false,
            model: self.files_read.clone(),
        };
        self.begin_recording(chosen, (0..copies).collect(), every, Sink::Table(table));
        Ok(())
    }

    /// Gives the rows away that were kept since [`start_table`](Self::start_table).
    ///
    /// # Errors
    ///
    /// When none are kept.
    pub fn finish_table(&mut self) -> Result<Table, SessionError> {
        let is_table = |recording: &mut super::Recording| matches!(recording.sink, Sink::Table(_));
        let recording = self.recording.take_if(is_table);
        let taken = recording.and_then(|mut recording| match &mut recording.sink {
            Sink::Table(table) => Some(table.take()),
            _ => None,
        });
        taken.ok_or_else(|| SessionError::Request("no table is open".into()))
    }
}

impl Table {
    pub(super) fn add(&mut self, time: f64, copy: usize, numbers: &[f64]) {
        if self.numbers.len() + self.columns.len() <= self.most {
            #[allow(clippy::cast_precision_loss, reason = "there are at most 2^32 copies")]
            self.numbers.extend([time, copy as f64]);
            self.numbers.extend(numbers);
        }
    }

    /// Whether so many rows would no longer fit, and others can be given up for them.
    pub(super) fn is_full(&self, rows: usize) -> bool {
        self.is_free && self.numbers.len() + rows * self.columns.len() > self.most
    }

    /// Gives up the rows of every second time. Returns how many times there were.
    pub(super) fn thin(&mut self) -> u64 {
        let width = self.columns.len();
        let (mut times, mut kept, mut last) = (0, 0, f64::NAN);
        for row in 0..self.numbers.len() / width {
            let time = self.numbers[row * width];
            // The rows of all copies at one time follow each other.
            if time != last {
                (times, last) = (times + 1, time);
            }
            if times % 2 == 1 {
                self.numbers.copy_within(row * width..(row + 1) * width, kept);
                kept += width;
            }
        }
        self.numbers.truncate(kept);
        self.is_thinned = true;
        self.every = self.every.saturating_mul(2);
        times
    }

    /// The table, which leaves an empty one behind.
    fn take(&mut self) -> Self {
        let mut numbers = std::mem::take(&mut self.numbers);
        // A run that ended early did not need all.
        numbers.shrink_to_fit();
        Self {
            columns: std::mem::take(&mut self.columns),
            names: std::mem::take(&mut self.names),
            numbers,
            most: self.most,
            every: self.every,
            is_free: self.is_free,
            is_thinned: self.is_thinned,
            model: std::mem::take(&mut self.model),
        }
    }

    /// Its columns. The first is the time, and the second the number of the copy.
    #[must_use]
    pub fn columns(&self) -> &[TableColumn] {
        &self.columns
    }

    /// The rows, each with a number for every column. A limit that is not set is no number.
    /// The rows of all copies at one time follow each other.
    pub fn rows(&self) -> impl ExactSizeIterator<Item = &[f64]> + DoubleEndedIterator {
        self.numbers.chunks_exact(self.columns.len())
    }

    /// How many steps are between two rows of a copy.
    #[must_use]
    pub fn every_steps(&self) -> u64 {
        self.every
    }

    /// Whether rows were given up because the memory was full. A file of a recording would have
    /// them.
    #[must_use]
    pub fn is_thinned(&self) -> bool {
        self.is_thinned
    }

    /// The places of the columns that a pattern chooses, without the time and the copy.
    ///
    /// # Errors
    ///
    /// When it chooses nothing.
    pub fn choose(&self, pattern: &str) -> Result<Vec<usize>, SessionError> {
        let own = || self.columns.iter().enumerate().skip(2);
        let chosen = own().filter(|(_, column)| is_chosen(pattern, &column.path));
        let chosen: Vec<_> = chosen.map(|(place, _)| place).collect();
        if chosen.is_empty() {
            let suggestion = nearest(pattern, own().map(|(_, column)| &*column.path));
            return Err(SessionError::UnknownValue {
                path: pattern.into(),
                suggestion: suggestion.map(str::to_owned),
            });
        }
        Ok(chosen)
    }

    /// Writes all rows into a file. Unless the table [is thinned](Self::is_thinned), it is the
    /// same as that of a recording. The end of its name tells its form: `.csv` or `.parquet`.
    ///
    /// # Errors
    ///
    /// When the file exists and may not be replaced, belongs to the model or cannot be
    /// written.
    pub fn save_with(
        &self,
        path: &Path,
        overwrite: bool,
        storage: &dyn Storage,
    ) -> Result<RecordingSummary, SessionError> {
        let format: RecordFormat = format_of(path)?;
        let mut file = Sink::file(path, format, &self.names, overwrite, &self.model, storage)?;
        for row in self.rows() {
            #[allow(
                clippy::cast_possible_truncation,
                clippy::cast_sign_loss,
                reason = "it was made of the number of a copy"
            )]
            let copy = row[1] as usize;
            file.add(row[0], copy, &row[2..]).map_err(|error| recording_error(path, &error))?;
        }
        file.finish().map_err(|error| recording_error(path, &error))?;
        Ok(RecordingSummary {
            path: path.to_owned(),
            format,
            rows: self.rows().len() as u64,
            columns: self.names.clone(),
        })
    }
}
