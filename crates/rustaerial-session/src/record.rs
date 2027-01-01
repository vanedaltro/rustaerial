//! Records values of a run into a file.

mod csv;
mod file;
mod parquet;
mod table;

use std::io::{self, ErrorKind};
use std::path::{Path, PathBuf};

use rustaerial::Simulation;
use rustaerial::format::{Disk, Files};
use serde::{Deserialize, Serialize};

use crate::run::whole;
use crate::session::Looked;
use crate::time::Clock;
use crate::values::{Motions, Selected, Slots, Source, Values, reserve};
use crate::{Session, SessionError, Storage};
use csv::Csv;
use file::GrowingFile;
use parquet::Parquet;
pub use table::{Table, TableColumn, TableRequest};

/// What is recorded if nothing is chosen: how everything moves, the control values, and
/// what sensors show.
pub const DEFAULT_RECORDING: &[&str] = &[
    "body/*/position",
    "body/*/attitude",
    "body/*/velocity",
    "body/*/angular_velocity",
    "joint/*/position",
    "joint/*/attitude",
    "joint/*/velocity",
    "actuator/*/control",
    "rotor/*/speed",
    "battery/*/voltage",
    "battery/*/current",
    "battery/*/charge_left",
    "sensor/*/value",
];

/// The form of a recording. Both have the same columns: `time [s]`, `copy`, and one
/// for each number, with its path and unit as in `body/chassis/position/x [m]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RecordFormat {
    /// Text, for any program.
    Csv,
    /// Apache Parquet, smaller and faster to read.
    Parquet,
}

/// How often there is a row.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RecordRate {
    /// This many times in each second of simulated time. There must be a whole number of
    /// steps between two rows.
    Hertz(f64),
    /// After this many steps, at least one.
    EverySteps(u64),
}

impl RecordRate {
    /// The rate nearest to 100 rows per second that fits steps of this length in seconds.
    #[must_use]
    pub fn usual(timestep: f64) -> Self {
        let miss = |steps: f64| (1.0 / (steps * timestep) - 100.0).abs();
        let fewer = (0.01 / timestep).floor().max(1.0);
        let steps = if miss(fewer + 1.0) < miss(fewer) { fewer + 1.0 } else { fewer };
        Self::EverySteps(whole(steps))
    }
}

/// What to record.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RecordRequest {
    /// The file.
    pub path: PathBuf,
    /// Its form. Without one, the end of its name tells: `.csv` or `.parquet`.
    #[serde(default)]
    pub format: Option<RecordFormat>,
    /// Paths and patterns, such as `body/chassis` or `rotor/*/speed`. If there are none,
    /// [`DEFAULT_RECORDING`]. What is not a number is left out, unless it has just this
    /// path.
    #[serde(default)]
    pub values: Vec<String>,
    /// How often.
    pub rate: RecordRate,
    /// Which copies, or all of them.
    #[serde(default)]
    pub copies: Option<Vec<usize>>,
    /// Whether an existing file is replaced. The files of the model never are.
    #[serde(default)]
    pub overwrite: bool,
}

/// A recording that is finished.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct RecordingSummary {
    /// The file.
    pub path: PathBuf,
    /// Its form.
    pub format: RecordFormat,
    /// How many rows it has.
    pub rows: u64,
    /// The names of its columns.
    pub columns: Vec<String>,
}

enum Sink {
    Csv(Csv),
    Parquet(Box<Parquet>),
    /// Stays in memory.
    Table(Table),
}

impl Sink {
    /// Begins a file. `model` are the files of the model, which are never replaced.
    fn file(
        path: &Path,
        format: RecordFormat,
        names: &[String],
        overwrite: bool,
        model: &[PathBuf],
        storage: &dyn Storage,
    ) -> Result<Self, SessionError> {
        let problem = |error: io::Error| recording_error(path, &error);
        if let Some(problem) = belongs_to_model(model, path, storage) {
            return Err(SessionError::Recording { path: path.to_owned(), problem });
        }
        let file = GrowingFile::create(path, overwrite, storage).map_err(problem)?;
        match format {
            RecordFormat::Csv => Csv::new(file, names).map(Self::Csv),
            RecordFormat::Parquet => {
                Parquet::new(file, names).map(|file| Self::Parquet(Box::new(file)))
            }
        }
        .map_err(problem)
    }

    fn add(&mut self, time: f64, copy: usize, numbers: &[f64]) -> io::Result<()> {
        match self {
            Self::Csv(csv) => csv.add(time, copy, numbers),
            Self::Parquet(parquet) => parquet.add(time, copy, numbers),
            Self::Table(table) => {
                table.add(time, copy, numbers);
                Ok(())
            }
        }
    }

    /// Writes what is not in the file yet.
    fn finish(&mut self) -> io::Result<()> {
        match self {
            Self::Csv(csv) => csv.flush(),
            Self::Parquet(parquet) => parquet.write(),
            Self::Table(_) => Ok(()),
        }
    }
}

/// Where the numbers of a column come from.
enum Column {
    /// A place in the state.
    Slot(Slots),
    /// One of the numbers of a value that has to be calculated.
    Other(Source, usize),
    /// The number of the copy.
    Copy,
    /// A parameter, which is read before each run.
    Parameter(Selected, f64),
}

/// An open recording.
pub(crate) struct Recording {
    /// Nothing if it stays in memory.
    file: Option<(PathBuf, RecordFormat)>,
    names: Vec<String>,
    /// What the columns after the time and the copy show.
    selected: Vec<Selected>,
    columns: Vec<Column>,
    copies: Vec<usize>,
    /// The number of steps from row to row.
    every: u64,
    /// The steps of the session at the next row.
    next: u64,
    rows: u64,
    sink: Sink,
    /// Only if a column needs it.
    motions: Option<Motions>,
    /// The numbers of a row, to use the memory again.
    row: Vec<f64>,
    /// Whether everything is in the file, or no more can be written.
    is_closed: bool,
}

impl Session {
    /// Begins to record. The first row is the state at the beginning of the next run,
    /// and the others follow through all runs and pauses until
    /// [`finish_recording`](Self::finish_recording). A copy that fails has no rows after
    /// that.
    ///
    /// An existing file is lost here if it may be replaced. So use
    /// [`check_run`](Self::check_run) before, if the run could be refused.
    ///
    /// The file can be read at any time, also if the program is killed. CSV then lacks
    /// at most about the last 10 ms of real time. Parquet lacks the last part: at most
    /// 512 rows or an eighth of the file.
    ///
    /// # Errors
    ///
    /// When a value cannot be recorded, the rate does not fit the steps, the file exists
    /// and may not be replaced, or another recording is open.
    pub fn start_recording(&mut self, request: &RecordRequest) -> Result<(), SessionError> {
        self.check_no_recording()?;
        let format = match request.format {
            Some(format) => format,
            None => format_of(&request.path)?,
        };
        let every = steps_between(request.rate, self.simulation.model().options().timestep)?;
        let copies = self.copies_of(request)?;
        let chosen = self.columns_of(&request.values, &Disk)?;
        let names = self.names_of(&chosen);
        let RecordRequest { path, overwrite, .. } = request;
        let sink = Sink::file(path, format, &names, *overwrite, &self.files_read, &Disk)?;
        self.begin_recording(chosen, copies, every, sink);
        if let Some(recording) = &mut self.recording {
            recording.file = Some((path.clone(), format));
        }
        Ok(())
    }

    fn check_no_recording(&self) -> Result<(), SessionError> {
        if self.recording.is_some() {
            return Err(SessionError::Request("another recording is still open".into()));
        }
        Ok(())
    }

    /// The names of all columns.
    fn names_of(&self, chosen: &[(Selected, f64)]) -> Vec<String> {
        let own = chosen.iter().map(|&(selected, _)| column_name(&self.values, selected));
        ["time [s]".to_owned(), "copy".to_owned()].into_iter().chain(own).collect()
    }

    /// Lets the next run add rows with these numbers to a file or table.
    fn begin_recording(
        &mut self,
        chosen: Vec<(Selected, f64)>,
        copies: Vec<usize>,
        every: u64,
        sink: Sink,
    ) {
        let mut columns = Vec::with_capacity(chosen.len());
        for &(selected, number) in &chosen {
            let entry = self.values.entry(selected);
            let component = selected.component.unwrap_or(0);
            columns.push(match entry.source {
                Source::State { slots, .. } => {
                    Column::Slot(Slots { first: slots.first + component, count: 1, ..slots })
                }
                Source::Parameter(..) | Source::Seed => Column::Parameter(selected, number),
                Source::Copy => Column::Copy,
                source => Column::Other(source, component),
            });
        }
        let needs_motions =
            |column: &Column| matches!(column, Column::Other(source, _) if source.needs_motions());
        let motions =
            columns.iter().any(needs_motions).then(|| Motions::new(self.simulation.model()));
        self.recording = Some(Recording {
            file: None,
            row: Vec::with_capacity(columns.len()),
            names: self.names_of(&chosen),
            selected: chosen.into_iter().map(|(selected, _)| selected).collect(),
            columns,
            copies,
            every,
            next: self.steps,
            rows: 0,
            sink,
            motions,
            is_closed: false,
        });
    }

    /// Writes the rest and closes the file. This also happens when the session ends, but
    /// then nobody hears of an error.
    ///
    /// # Errors
    ///
    /// When no recording is open, or the rest cannot be written.
    pub fn finish_recording(&mut self) -> Result<RecordingSummary, SessionError> {
        let none = || SessionError::Request("no recording is open".into());
        let recording = self.recording.take_if(|recording| recording.file.is_some());
        let mut recording = recording.ok_or_else(none)?;
        let (path, format) = recording.file.take().ok_or_else(none)?;
        recording.close().map_err(|error| recording_error(&path, &error))?;
        Ok(RecordingSummary {
            path,
            format,
            rows: recording.rows,
            columns: std::mem::take(&mut recording.names),
        })
    }

    /// Whether a recording is open.
    #[must_use]
    pub fn is_recording(&self) -> bool {
        self.recording.is_some()
    }

    fn copies_of(&self, request: &RecordRequest) -> Result<Vec<usize>, SessionError> {
        let count = self.simulation.states().copies();
        let Some(copies) = &request.copies else { return Ok((0..count).collect()) };
        let mut copies = copies.clone();
        copies.sort_unstable();
        copies.dedup();
        match copies.last() {
            None => Err(SessionError::Request("no copy is chosen for the recording".into())),
            Some(&copy) if copy >= count => {
                let problem = format!("there is no copy {copy}: there are {count}, counted from 0");
                Err(SessionError::Request(problem))
            }
            Some(_) => Ok(copies),
        }
    }

    /// The numbers to record, each once, and what they are now in the first copy.
    fn columns_of(
        &self,
        patterns: &[String],
        files: &dyn Files,
    ) -> Result<Vec<(Selected, f64)>, SessionError> {
        let mut columns = Vec::new();
        let mut known = std::collections::HashSet::new();
        let mut looked = Looked::default();
        let mut add = |chosen: Vec<Selected>| {
            let mut is_number = false;
            for selected in chosen {
                reserve(files, 0)?;
                let data = self.read_selected(selected, 0, &mut looked)?;
                if let Some([number]) = data.numbers().as_deref() {
                    is_number = true;
                    if known.insert(selected) {
                        columns.push((selected, *number));
                    }
                }
            }
            Ok::<_, SessionError>(is_number)
        };
        for pattern in patterns {
            if !add(self.values.choose(pattern, files)?)? {
                return Err(SessionError::value(pattern, "it is no number, so it has no curve"));
            }
        }
        if patterns.is_empty() {
            // Not every model has all of these.
            for pattern in DEFAULT_RECORDING {
                add(self.values.choose(pattern, files).unwrap_or_default())?;
            }
            reserve(files, 0)?;
        }
        if columns.is_empty() {
            return Err(SessionError::Request("there is nothing to record".into()));
        }
        Ok(columns)
    }

    /// Reads the recorded parameters again, because they can change between runs.
    pub(crate) fn refresh_recording(&mut self) -> Result<(), SessionError> {
        let Some(mut recording) = self.recording.take() else { return Ok(()) };
        let mut result = Ok(());
        let mut looked = Looked::default();
        for column in &mut recording.columns {
            if let Column::Parameter(selected, number) = column {
                match self.read_selected(*selected, 0, &mut looked) {
                    // A limit can be taken away.
                    Ok(data) => {
                        *number = data.numbers().map_or(f64::NAN, |numbers| numbers[0]);
                    }
                    Err(error) => result = Err(error),
                }
            }
        }
        self.recording = Some(recording);
        result
    }

    /// Adds the rows of this moment if they are due. After an error, the recording is
    /// closed.
    pub(crate) fn record_rows(&mut self) -> Result<(), SessionError> {
        let Some(recording) = &mut self.recording else { return Ok(()) };
        if recording.next != self.steps {
            return Ok(());
        }
        let result = recording.add_rows(&self.simulation, &self.clock, self.steps);
        self.end_recording_after(result)
    }

    /// Lets the system have what is recorded so far.
    pub(crate) fn flush_recording(&mut self) -> Result<(), SessionError> {
        let result = match &mut self.recording {
            Some(Recording { sink: Sink::Csv(csv), .. }) => csv.flush(),
            // It writes whole parts by itself.
            _ => Ok(()),
        };
        self.end_recording_after(result)
    }

    fn end_recording_after(&mut self, result: io::Result<()>) -> Result<(), SessionError> {
        let Err(error) = result else { return Ok(()) };
        let mut path = PathBuf::new();
        if let Some(mut recording) = self.recording.take() {
            // Another try would write some rows twice.
            recording.is_closed = true;
            path = recording.file.take().map_or_default(|(path, _)| path);
        }
        Err(recording_error(&path, &error))
    }
}

impl Recording {
    pub fn every(&self) -> u64 {
        self.every
    }

    /// The steps of the session at the next row.
    pub fn next_row(&self) -> u64 {
        self.next
    }

    pub fn has_rows(&self) -> bool {
        self.rows > 0
    }

    /// Begins with the state at the start, if it has no rows yet.
    pub fn begin_at_start(&mut self) {
        self.next = 0;
    }

    /// Refuses values with other units than the names of the columns say.
    pub fn check_units(&self, values: &Values) -> Result<(), SessionError> {
        // The first two are the time and the copy.
        for (name, &selected) in self.names.iter().skip(2).zip(&self.selected) {
            if *name != column_name(values, selected) {
                let problem = "its unit would change while it is recorded; finish the recording \
                               first";
                return Err(SessionError::value(&values.path(selected), problem));
            }
        }
        Ok(())
    }

    fn add_rows(
        &mut self,
        simulation: &Simulation<f64>,
        clock: &Clock,
        steps: u64,
    ) -> io::Result<()> {
        if let Sink::Table(table) = &mut self.sink
            && table.is_full(self.copies.len())
        {
            let before = table.thin();
            let every = std::mem::replace(&mut self.every, table.every_steps());
            // The first time is kept, so the third, the fifth and so on are too.
            if before % 2 == 1 {
                self.next = steps.saturating_add(every);
                return Ok(());
            }
        }
        let time = clock.time(steps);
        let model = simulation.model();
        for &number in &self.copies {
            // A copy that failed has made fewer steps.
            let copy = simulation.states().copy(number).filter(|copy| copy.steps() == steps);
            let Some(copy) = copy else { continue };
            if let Some(motions) = &mut self.motions {
                motions.look_at(model, &copy);
            }
            self.row.clear();
            for column in &self.columns {
                let row = &mut self.row;
                match column {
                    Column::Slot(slots) => slots.read(&copy, |number| row.push(number)),
                    Column::Other(source, component) => {
                        let mut index = 0;
                        source.read_copy(model, &copy, self.motions.as_ref(), |number| {
                            if index == *component {
                                row.push(number);
                            }
                            index += 1;
                        });
                    }
                    #[allow(clippy::cast_precision_loss, reason = "there are at most 2^32")]
                    Column::Copy => row.push(number as f64),
                    Column::Parameter(_, number) => row.push(*number),
                }
            }
            self.sink.add(time, number, &self.row)?;
            self.rows += 1;
        }
        self.next = steps.saturating_add(self.every);
        Ok(())
    }

    fn close(&mut self) -> io::Result<()> {
        if self.is_closed {
            return Ok(());
        }
        self.is_closed = true;
        self.sink.finish()
    }
}

impl Drop for Recording {
    fn drop(&mut self) {
        // Nobody is there to hear of an error.
        let _ = self.close();
    }
}

/// Why a file cannot be written: it is one of those that the model was read from.
pub(crate) fn belongs_to_model(
    model: &[PathBuf],
    path: &Path,
    storage: &dyn Storage,
) -> Option<String> {
    let is_read = model.iter().any(|file| storage.is_same_file(file, path));
    is_read.then(|| "this file belongs to the model, so it is not replaced".into())
}

pub(crate) fn column_name(values: &Values, selected: Selected) -> String {
    let path = values.path(selected);
    match values.entry(selected).info.unit {
        "" | "1" => path,
        unit => format!("{path} [{unit}]"),
    }
}

fn recording_error(path: &Path, error: &io::Error) -> SessionError {
    let problem = match error.kind() {
        ErrorKind::AlreadyExists => "this file exists already, and may not be replaced".into(),
        _ => error.to_string(),
    };
    SessionError::Recording { path: path.to_owned(), problem }
}

pub(crate) fn format_of(path: &Path) -> Result<RecordFormat, SessionError> {
    let end = path.extension().and_then(|end| end.to_str()).unwrap_or_default();
    match end.to_ascii_lowercase().as_str() {
        "csv" => Ok(RecordFormat::Csv),
        "parquet" => Ok(RecordFormat::Parquet),
        _ => Err(SessionError::Request(format!(
            "{}: the name must end with .csv or .parquet, or the format must be given",
            path.display()
        ))),
    }
}

/// How many steps are between two rows. A rate that does not fit is refused: rows at
/// changing distances, or at other times than those asked for, would surprise later.
fn steps_between(rate: RecordRate, timestep: f64) -> Result<u64, SessionError> {
    let hertz = match rate {
        RecordRate::EverySteps(0) => {
            return Err(SessionError::Request("there must be a step between two rows".into()));
        }
        RecordRate::EverySteps(steps) => return Ok(steps),
        RecordRate::Hertz(hertz) => hertz,
    };
    if !hertz.is_finite() || hertz <= 0.0 {
        return Err(SessionError::Request("the recording rate must be above zero".into()));
    }
    let steps = 1.0 / (hertz * timestep);
    let nearest = steps.round();
    // People type rates with six digits, as the message below has them.
    if nearest >= 1.0 && (steps - nearest).abs() <= 1e-5 * nearest {
        return Ok(whole(nearest));
    }
    let rate = |steps: f64| shorter(1.0 / (steps * timestep));
    let possible = if steps < 1.0 {
        format!("the most is {} Hz, which is every step", rate(1.0))
    } else {
        format!("{} Hz and {} Hz do", rate(steps.ceil()), rate(steps.floor()))
    };
    let step = shorter(timestep * 1000.0);
    Err(SessionError::Request(format!(
        "a recording rate of {hertz} Hz does not fit steps of {step} ms: {possible}"
    )))
}

/// Six digits are enough for a message.
fn shorter(number: f64) -> String {
    let rounded: Option<f64> = format!("{number:.5e}").parse().ok();
    rounded.unwrap_or(number).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rate_must_fit_the_steps() {
        let steps = |hertz, timestep| steps_between(RecordRate::Hertz(hertz), timestep);
        assert_eq!(steps(100.0, 0.002), Ok(5));
        assert_eq!(steps(500.0, 0.002), Ok(1));
        assert_eq!(steps(0.1, 0.002), Ok(5000));
        assert_eq!(steps(60.0, 1.0 / 240.0), Ok(4));
        let text = |hertz, timestep| steps(hertz, timestep).unwrap_err().to_string();
        assert_eq!(
            text(60.0, 0.002),
            "a recording rate of 60 Hz does not fit steps of 2 ms: 55.5556 Hz and 62.5 Hz do"
        );
        assert_eq!(
            text(1000.0, 0.002),
            "a recording rate of 1000 Hz does not fit steps of 2 ms: the most is 500 Hz, \
             which is every step"
        );
        for hertz in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(steps(hertz, 0.002).is_err());
        }
        assert!(steps_between(RecordRate::EverySteps(0), 0.002).is_err());
    }

    #[test]
    fn the_usual_rate_is_the_nearest_to_100_hz() {
        for (timestep, steps) in [
            (0.002, 5),
            (0.001, 10),
            (0.01, 1),
            (0.02, 1),
            (1.0 / 240.0, 2),
            // 71 Hz is nearer than 143 Hz, and 83 Hz nearer than 125 Hz.
            (0.007, 2),
            (0.004, 3),
            (0.0001, 100),
        ] {
            assert_eq!(RecordRate::usual(timestep), RecordRate::EverySteps(steps), "{timestep}");
        }
    }

    #[test]
    fn the_rates_of_the_message_are_accepted() {
        for timestep in [0.001, 0.002, 0.0025, 0.005, 0.007, 1.0 / 240.0, 1.0 / 3.0] {
            for every in 1..500_u32 {
                // Between two rates that fit.
                let hertz = 1.0 / ((f64::from(every) + 0.5) * timestep);
                let error = steps_between(RecordRate::Hertz(hertz), timestep).unwrap_err();
                let error = error.to_string();
                let (_, rates) = error.split_once(" ms: ").unwrap();
                let rates: Vec<f64> =
                    rates.split(' ').filter_map(|word| word.parse().ok()).collect();
                let steps =
                    rates.iter().map(|rate| steps_between(RecordRate::Hertz(*rate), timestep));
                let steps: Vec<_> = steps.collect();
                assert_eq!(steps, [Ok(u64::from(every) + 1), Ok(u64::from(every))], "{error}");
            }
        }
    }
}
