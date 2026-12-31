//! `read_result` and `save_result`.

use std::path::Path;

use rustaerial_session::{Table, TableColumn};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};

use super::{check_from, check_paths};
use crate::answer::{Answer, Refusal};
use crate::work::Call;

pub const READ: &str = "\
Show the curves of a run. Each has its first, last, smallest and largest number, the mean, and \
some points as [time in s, value]. If there are more rows than points, the points are where the \
curve turns, and some on the way, so peaks are never lost. With `full` it shows \
every row, in parts: choose a few `values` and a short time.";

pub const SAVE: &str = "\
Write all rows of a result to a file for other programs, with all digits. It is the same file that \
`rustaerial run --record` makes, unless the run says in `rows_were_given_up` that its curves needed \
too much memory.";

/// Points of each curve: if nobody says it, and the least and most.
const POINTS: usize = 30;
const FEWEST_POINTS: usize = 4;
const MOST_POINTS: usize = 200;
/// A wider row would be cut.
const MOST_COLUMNS: usize = 100;

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ReadArguments {
    /// The name that run gave, such as result-1.
    result: String,
    /// The curves to show, as paths or patterns, such as "body/chassis/position/z" or
    /// "rotor/*/speed". All without it.
    #[serde(default)]
    values: Vec<String>,
    /// The copy, counted from 0.
    #[serde(default)]
    copy: usize,
    /// Only what is not before this time, in seconds of simulated time.
    #[serde(default)]
    start_s: Option<f64>,
    /// Only what is not after this time, in seconds of simulated time.
    #[serde(default)]
    end_s: Option<f64>,
    /// The most points of each curve, from 4 to 200. 30 without it.
    #[serde(default)]
    points: Option<usize>,
    /// Whether to show every row with every digit, and not some points.
    #[serde(default)]
    full: bool,
    /// How many curves, or rows with `full`, to leave out at the beginning: `next` of the last
    /// answer.
    #[serde(default)]
    from: usize,
}

#[derive(Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SaveArguments {
    /// The name that run gave, such as result-1.
    result: String,
    /// The new file, which ends with .csv or .parquet.
    file: String,
    /// Whether the file is replaced if it exists.
    #[serde(default)]
    overwrite: bool,
}

/// A curve in short.
#[derive(Serialize)]
struct Curve<'t> {
    #[serde(flatten)]
    column: &'t TableColumn,
    first: f64,
    last: f64,
    min: Option<f64>,
    min_at_s: Option<f64>,
    max: Option<f64>,
    max_at_s: Option<f64>,
    mean: Option<f64>,
    /// Whether `points` has fewer than there are rows.
    is_thinned: bool,
    points: Vec<[f64; 2]>,
}

pub fn read(call: &Call, arguments: ReadArguments) -> Result<Answer, Refusal> {
    let points = arguments.points.unwrap_or(POINTS);
    if !(FEWEST_POINTS..=MOST_POINTS).contains(&points) {
        return Err(Refusal::new(format!(
            "`points` must be from {FEWEST_POINTS} to {MOST_POINTS}. With `full`, you get every \
             row."
        )));
    }
    check_paths(&arguments.values)?;
    let result = call.state.results.get(&arguments.result)?;
    let table = &result.table;
    let columns = choose(call, table, &arguments.values)?;
    let rows = rows_of(table, &arguments)?;
    let from = arguments.from;
    let answer = Answer::default()
        .with("run", &result.run)
        .with("copy", &arguments.copy)
        .with("rows", &rows.len())
        .with("first_row_s", &rows[0][0])
        .with("last_row_s", &rows[rows.len() - 1][0]);
    if arguments.full {
        return in_full(answer, table, &columns, &rows, from);
    }
    check_from(from, columns.len())?;
    let curves = columns[from..].iter().map(|&column| Curve::new(table, column, &rows, points));
    let more = "call read_result again with `from` as in `next`, or choose `values`";
    let summary = "Null means that there is no number. To see every row of a part, call \
                   read_result with `full`, some `values`, `start_s` and `end_s`.";
    Ok(answer.with_summary(summary).with_list("curves", curves, from, columns.len(), more))
}

/// The columns that somebody asked for, each once.
fn choose(call: &Call, table: &Table, patterns: &[String]) -> Result<Vec<usize>, Refusal> {
    if patterns.is_empty() {
        return Ok((2..table.columns().len()).collect());
    }
    let mut chosen = Vec::new();
    let mut is_chosen = vec![false; table.columns().len()];
    for pattern in patterns {
        call.go_on()?;
        let found = table.choose(pattern).map_err(|error| {
            Refusal::new(
                "The result has no such curve. Call read_result without `values` to see which it \
                 has, or run again with this one among the `values`.",
            )
            .with("message", &error.to_string())
        })?;
        for column in found {
            if !std::mem::replace(&mut is_chosen[column], true) {
                chosen.push(column);
            }
        }
    }
    Ok(chosen)
}

/// The rows of a copy at the times that somebody asked for, at least one.
fn rows_of<'t>(table: &'t Table, arguments: &ReadArguments) -> Result<Vec<&'t [f64]>, Refusal> {
    let start = arguments.start_s.unwrap_or(f64::NEG_INFINITY);
    let end = arguments.end_s.unwrap_or(f64::INFINITY);
    #[allow(clippy::cast_precision_loss, reason = "there are at most 1024 copies")]
    let copy = arguments.copy as f64;
    let is_chosen = |row: &&[f64]| row[1] == copy && row[0] >= start && row[0] <= end;
    let rows: Vec<_> = table.rows().filter(is_chosen).collect();
    if rows.is_empty() {
        let time = |row: Option<&[f64]>| row.map(|row| row[0]);
        return Err(Refusal::new(
            "The result has no row for this copy at this time. `first_s` and `last_s` are the \
             first and last time of all rows.",
        )
        .with("first_s", &time(table.rows().next()))
        .with("last_s", &time(table.rows().next_back())));
    }
    Ok(rows)
}

fn in_full(
    answer: Answer,
    table: &Table,
    columns: &[usize],
    rows: &[&[f64]],
    from: usize,
) -> Result<Answer, Refusal> {
    if columns.len() > MOST_COLUMNS {
        return Err(Refusal::new(format!(
            "With `full`, at most {MOST_COLUMNS} curves can be shown side by side, and these are \
             {}. Choose fewer with `values`.",
            columns.len()
        )));
    }
    check_from(from, rows.len())?;
    let named = |column: &TableColumn| json!({ "path": column.path, "unit": column.unit });
    let names = std::iter::once(&0).chain(columns).map(|&column| named(&table.columns()[column]));
    let names: Vec<Value> = names.collect();
    let shown = rows[from..].iter().map(|row| {
        std::iter::once(&0).chain(columns).map(|&column| row[column]).collect::<Vec<_>>()
    });
    let more = "call read_result again with `from` as in `next`; save_result writes all to a file";
    let summary = "Each row has one number for each of `columns`. Null means that there is none.";
    Ok(answer.with_summary(summary).with("columns", &names).with_list(
        "table",
        shown,
        from,
        rows.len(),
        more,
    ))
}

impl<'t> Curve<'t> {
    /// There is at least one row.
    fn new(table: &'t Table, column: usize, rows: &[&[f64]], points: usize) -> Self {
        let numbers = || rows.iter().map(|row| [row[0], row[column]]);
        let finite = || numbers().filter(|[_, number]| number.is_finite());
        let min = finite().min_by(|a, b| a[1].total_cmp(&b[1]));
        // The first of several equal ones, as for the smallest.
        let max = finite().rev().max_by(|a, b| a[1].total_cmp(&b[1]));
        let count = finite().count();
        // Dividing first keeps the sum of very large numbers finite.
        #[allow(clippy::cast_precision_loss, reason = "a mean has a rounding error anyway")]
        let mean =
            (count > 0).then(|| finite().map(|[_, number]| number / count as f64).sum::<f64>());
        Self {
            column: &table.columns()[column],
            first: rows[0][column],
            last: rows[rows.len() - 1][column],
            min: min.map(|[_, number]| number),
            min_at_s: min.map(|[time, _]| time),
            max: max.map(|[_, number]| number),
            max_at_s: max.map(|[time, _]| time),
            mean,
            is_thinned: rows.len() > points,
            points: thinned(rows, column, points),
        }
    }
}

/// At most so many points of a curve: the first, the last, and from each stretch between them
/// where it turns, or else one point on the way. A peak of a single row is always among them.
fn thinned(rows: &[&[f64]], column: usize, most: usize) -> Vec<[f64; 2]> {
    if rows.len() <= most {
        return rows.iter().map(|row| [row[0], row[column]]).collect();
    }
    // A stretch can give two points. Most give only one, so there is often room for more of
    // them.
    let stretches = [most - 2, (most - 2) * 3 / 4, (most - 2) / 2];
    let mut tries = stretches.iter().map(|&count| in_stretches(rows, column, count));
    tries.find(|points| points.len() <= most).unwrap_or_default()
}

fn in_stretches(rows: &[&[f64]], column: usize, count: usize) -> Vec<[f64; 2]> {
    let point = |place: usize| [rows[place][0], rows[place][column]];
    let number = |place: usize| rows[place][column];
    let is_turn = |place: usize| {
        let [before, here, after] = [place - 1, place, place + 1].map(number);
        // Also beside what is no number.
        !((before < here && here < after) || (before > here && here > after))
    };
    let last = rows.len() - 1;
    let length = (last - 1).div_ceil(count);
    let mut points = vec![point(0)];
    for begin in (1..last).step_by(length) {
        let end = (begin + length).min(last);
        // What is no number is shown only if there is nothing else.
        let places = || (begin..end).filter(|place| !number(*place).is_nan());
        let low = places().min_by(|a, b| number(*a).total_cmp(&number(*b))).unwrap_or(begin);
        let high = places().max_by(|a, b| number(*a).total_cmp(&number(*b))).unwrap_or(begin);
        let chosen = match (is_turn(low), is_turn(high)) {
            (true, true) if number(low) < number(high) => vec![low.min(high), low.max(high)],
            (true, _) => vec![low],
            (_, true) => vec![high],
            _ => vec![end - 1],
        };
        points.extend(chosen.into_iter().map(point));
    }
    points.push(point(last));
    points
}

pub fn save(call: &Call, arguments: SaveArguments) -> Result<Answer, Refusal> {
    let result = call.state.results.get(&arguments.result)?;
    let path = Path::new(&arguments.file);
    let summary = result.table.save_with(path, arguments.overwrite, &call.files())?;
    let words = if result.table.is_thinned() {
        "The result is written to `file`. It has fewer rows than a recording of the command line, \
         because the memory for curves was full during the run: with fewer `values` or a shorter \
         run, all are kept."
    } else {
        "The result is written to `file`."
    };
    Ok(Answer::new(words).with("file", &summary.path).with("rows", &summary.rows).with_list(
        "columns",
        &summary.columns,
        0,
        summary.columns.len(),
        "the first line of the file has all of them",
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn curve(numbers: impl IntoIterator<Item = f64>) -> Vec<Vec<f64>> {
        let rows = numbers.into_iter().enumerate();
        rows.map(|(time, number)| vec![f64::from(u32::try_from(time).unwrap()), number]).collect()
    }

    fn thin(rows: &[Vec<f64>], most: usize) -> Vec<[f64; 2]> {
        let rows: Vec<_> = rows.iter().map(|row| &**row).collect();
        thinned(&rows, 1, most)
    }

    /// Wherever a single row is different, it is among the points.
    #[test]
    fn no_peak_is_lost() {
        for count in [5, 6, 31, 100, 1001] {
            for most in [4, 5, 30, 200] {
                for place in 0..count {
                    for peak in [1.0, -1.0] {
                        let rows = curve((0..count).map(|at| if at == place { peak } else { 0.0 }));
                        let points = thin(&rows, most);
                        assert!(points.len() <= most, "{count} {most}: {}", points.len());
                        assert!(points.is_sorted_by(|a, b| a[0] < b[0]), "{points:?}");
                        let time = f64::from(u32::try_from(place).unwrap());
                        assert!(points.contains(&[time, peak]), "{count} {most} {place}");
                    }
                }
            }
        }
    }

    /// Nothing turns, so the points are spread evenly and all are used.
    #[test]
    fn a_curve_that_only_rises_has_even_points() {
        let points = thin(&curve((0..1001).map(f64::from)), 30);
        assert_eq!(points.len(), 30);
        assert!(points.windows(2).all(|pair| pair[1][0] - pair[0][0] <= 36.0), "{points:?}");
    }

    #[test]
    fn a_short_curve_is_complete_and_gaps_are_shown() {
        let rows = curve([1.0, 2.0, 2.0, 3.0]);
        assert_eq!(thin(&rows, 4), [[0.0, 1.0], [1.0, 2.0], [2.0, 2.0], [3.0, 3.0]]);
        let rows = curve([f64::NAN; 50]);
        let points = thin(&rows, 10);
        assert!(points.len() <= 10 && points.iter().all(|point| point[1].is_nan()));
        // A number counts more than none.
        let rows = curve((0..50).map(|at| if at == 20 { 7.0 } else { f64::NAN }));
        assert!(thin(&rows, 4).contains(&[20.0, 7.0]));
    }
}
