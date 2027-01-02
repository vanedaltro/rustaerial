//! Reads the files of wind fields: a heading that names the columns, and a row for each place.
//!
//! The rows can stand in any order. Which places there are is found from the rows, and the grid
//! has to be complete and evenly spaced.

use rustaerial_math::Vec3;
use rustaerial_model::air::{Axis, Grid};

use crate::aerial::curves::cells;
use crate::aerial::units::short;
use crate::document::Element;
use crate::files::{Files, why_missing};
use crate::memory::{self, reserve};
use crate::paths;
use crate::report::{Message, Place, Report};

/// After so many mistakes, a file is no such file, or damaged everywhere.
const MAX_MISTAKES: usize = 20;
/// The columns: first where and when, in the order of [`Axis`] in a grid, then the velocity.
const COLUMNS: [&str; 7] = ["x", "y", "z", "t", "u", "v", "w"];
/// Places, moments and speeds beyond this are mistakes.
const LARGEST: f64 = 1e9;
/// How far a place can be from where it should be, as a share of the distance between two. Files
/// have rounded numbers: 0, 0.33, 0.67 and 1 are evenly spaced.
const UNEVEN: f64 = 0.02;
/// Numbers that differ by less than this share of the whole axis are the same place, such as 0.3
/// and 0.30000000000000004.
const SAME: f64 = 1e-9;

/// The grid in the file of an element, with at most `room` places. `None` if something is wrong,
/// which is then reported.
pub(super) fn read(
    element: Element<'_>,
    room: usize,
    files: &dyn Files,
    report: &mut Report,
) -> Option<Grid> {
    // An empty one is reported already.
    let file = element.value("file").map(str::trim).filter(|file| !file.is_empty())?;
    let path = paths::join(paths::folder(&element.place().file), file);
    let content = match files.read(&path) {
        Ok(content) => content,
        Err(error) => {
            let text = if files.exists(&path) {
                format!("the file '{path}' cannot be read: {error}")
            } else {
                why_missing(files, &path)
            };
            report.error_at(element, "file", text);
            return None;
        }
    };
    let lines = content.split(|byte| *byte == b'\n').count();
    // No more than these become places.
    let size = lines.min(room).saturating_mul(memory::GRID_POINT).saturating_add(content.len());
    if let Err(problem) = reserve(files, size, 1) {
        report.error_at(element, "file", problem);
        return None;
    }
    parse(&content, &path, room, report)
}

fn parse(content: &[u8], path: &str, room: usize, report: &mut Report) -> Option<Grid> {
    let mut parser = Parser { path, report, mistakes: 0 };
    let Ok(text) = std::str::from_utf8(content) else {
        parser.mistake(0, "", 0, "this is no text in UTF-8, so it is no wind field");
        return None;
    };
    let text = text.trim_start_matches('\u{feff}');
    let lines = text.lines().enumerate().map(|(number, line)| (number + 1, line));
    let mut lines =
        lines.filter(|(_, line)| !line.trim().is_empty() && !line.trim().starts_with('#'));
    let Some((number, heading)) = lines.next() else {
        parser.mistake(0, "", 0, "the file is empty");
        return None;
    };
    let columns = parser.heading(number, heading)?;
    let mut rows = Vec::new();
    for (number, line) in lines {
        if let Some(values) = parser.row(number, line, &columns) {
            if rows.len() >= room {
                let most = Grid::MOST;
                let text = format!("all wind fields together have more than {most} places");
                parser.mistake(number, line, 0, text);
                return None;
            }
            rows.push(Row { values, line: u32::try_from(number).unwrap_or(u32::MAX) });
        }
        if parser.mistakes >= MAX_MISTAKES {
            return None;
        }
    }
    if parser.mistakes > 0 {
        return None;
    }
    if rows.is_empty() {
        parser.mistake(0, "", 0, "the file has a heading, but no rows");
        return None;
    }
    parser.grid(&rows)
}

/// A line of the file.
struct Row {
    /// In the order of [`COLUMNS`]. What the file does not have is zero.
    values: [f64; 7],
    line: u32,
}

struct Parser<'p> {
    path: &'p str,
    report: &'p mut Report,
    mistakes: usize,
}

impl Parser<'_> {
    /// Reports a mistake at the byte `at` of a line. Line 0 is the whole file.
    fn mistake(&mut self, number: usize, line: &str, at: usize, text: impl Into<String>) {
        let mut place = Place::whole_file(self.path);
        if number > 0 {
            place.line = u32::try_from(number).unwrap_or(u32::MAX);
            let column = line[..at].chars().count() + 1;
            place.column = u32::try_from(column).unwrap_or(u32::MAX);
        }
        self.mistakes += 1;
        self.report.add(Message::error(place, text));
        if self.mistakes == MAX_MISTAKES {
            let text = "the rest of the file is not read after so many mistakes";
            self.report.add(Message::error(Place::whole_file(self.path), text));
        }
    }

    /// Which of [`COLUMNS`] each column is.
    fn heading(&mut self, number: usize, line: &str) -> Option<Vec<usize>> {
        let mut columns = Vec::new();
        // With more, one is there twice.
        for (at, name) in cells(line).take(COLUMNS.len() + 1) {
            let known = COLUMNS.iter().position(|known| known.eq_ignore_ascii_case(name));
            let text = match known {
                Some(column) if columns.contains(&column) => {
                    format!("the column '{}' is there twice", COLUMNS[column])
                }
                Some(column) => {
                    columns.push(column);
                    continue;
                }
                None => format!(
                    "the first line must name the columns, which can be t, x, y, z, u, v and w, and \
                     not '{}'",
                    short(name)
                ),
            };
            self.mistake(number, line, at, text);
            return None;
        }
        let has = |range: std::ops::Range<usize>| columns.iter().any(|it| range.contains(it));
        if !has(0..4) || !has(4..7) {
            let text = "the columns need at least one of t, x, y and z, and one of u, v and w";
            self.mistake(number, line, 0, text);
            return None;
        }
        Some(columns)
    }

    fn row(&mut self, number: usize, line: &str, columns: &[usize]) -> Option<[f64; 7]> {
        let mut values = [0.0; 7];
        let mut all = cells(line);
        for (count, column) in columns.iter().enumerate() {
            let Some((at, cell)) = all.next() else {
                let text = format!("this row has {count} of {} numbers", columns.len());
                self.mistake(number, line, 0, text);
                return None;
            };
            match cell.parse::<f64>() {
                Ok(value) if value.abs() <= LARGEST => values[*column] = value,
                Ok(value) if value.is_finite() => {
                    self.mistake(number, line, at, format!("'{}' is too large", short(cell)));
                    return None;
                }
                _ => {
                    self.mistake(number, line, at, format!("'{}' is not a number", short(cell)));
                    return None;
                }
            }
        }
        if let Some((at, _)) = all.next() {
            let text = format!("this row has more than {} numbers", columns.len());
            self.mistake(number, line, at, text);
            return None;
        }
        Some(values)
    }

    fn grid(&mut self, rows: &[Row]) -> Option<Grid> {
        let mut axes = [Axis::default(); 4];
        for (column, axis) in axes.iter_mut().enumerate() {
            match axis_of(rows, column) {
                Ok(found) => *axis = found,
                Err((row, step)) => {
                    let name = COLUMNS[column];
                    let text = format!(
                        "{name} = {} does not fit: the places along {name} must be evenly spaced, \
                         which would be every {step}",
                        row.values[column]
                    );
                    self.mistake(row.line as usize, "", 0, text);
                    return None;
                }
            }
        }
        let counts = axes.map(|axis| axis.count);
        let places = counts.iter().fold(1_usize, |all, count| all.saturating_mul(*count));
        // With more places than rows there are holes. They are only looked for in a list that is
        // not much longer than the file.
        let is_near = places <= rows.len().saturating_mul(2);
        let mut lines = vec![0_u32; if is_near { places } else { 0 }];
        let mut velocities = vec![Vec3::ZERO; lines.len()];
        for row in rows.iter().filter(|_| is_near) {
            let mut number = 0;
            for (column, axis) in axes.iter().enumerate().rev() {
                number = number * axis.count + index(axis, row.values[column]);
            }
            let first = std::mem::replace(&mut lines[number], row.line);
            if first != 0 {
                let text = format!("line {first} has the same place already");
                self.mistake(row.line as usize, "", 0, text);
                return None;
            }
            let [.., u, v, w] = row.values;
            velocities[number] = Vec3::new(u, v, w);
        }
        if places != rows.len() {
            let [x, y, z, t] = counts;
            let mut text = format!(
                "the file has {} places, but the grid of its {x} x, {y} y, {z} z and {t} t has \
                 {places}",
                rows.len()
            );
            if let Some(hole) = lines.iter().position(|line| *line == 0) {
                let mut rest = hole;
                let [x, y, z, t] = axes.map(|axis| {
                    let place = rest % axis.count;
                    rest /= axis.count;
                    axis.place(place)
                });
                text = format!("{text}; there is none at x = {x}, y = {y}, z = {z}, t = {t}");
            }
            self.mistake(0, "", 0, text);
            return None;
        }
        let [x, y, z, times] = axes;
        Some(Grid { axes: [x, y, z], times, velocities: velocities.into() })
    }
}

/// The places in a column. The error is a row that does not fit, with the distance that the places
/// would need.
fn axis_of(rows: &[Row], column: usize) -> Result<Axis, (&Row, f64)> {
    let mut places: Vec<f64> = rows.iter().map(|row| row.values[column]).collect();
    places.sort_unstable_by(f64::total_cmp);
    let (Some(&first), Some(&last)) = (places.first(), places.last()) else {
        return Ok(Axis::default());
    };
    let same = SAME * (last - first);
    places.dedup_by(|next, kept| *next - *kept <= same);
    let count = places.len();
    if count == 1 {
        return Ok(Axis { first, ..Axis::default() });
    }
    #[allow(clippy::cast_precision_loss, reason = "at most a few million")]
    let steps = (count - 1) as f64;
    let axis = Axis { first, step: (last - first) / steps, count };
    let fits = |place: f64| (place - axis.place(index(&axis, place))).abs() <= UNEVEN * axis.step;
    match rows.iter().find(|row| !fits(row.values[column])) {
        Some(row) => Err((row, axis.step)),
        None => Ok(axis),
    }
}

/// The nearest place of an axis.
fn index(axis: &Axis, place: f64) -> usize {
    #[expect(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "not below zero")]
    let index = ((place - axis.first) / axis.step).round() as usize;
    index.min(axis.count - 1)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(text: &str) -> Result<Grid, String> {
        let mut report = Report::default();
        let found = parse(text.as_bytes(), "w.csv", 1000, &mut report);
        assert_eq!(found.is_none(), report.has_errors());
        found.ok_or_else(|| {
            let messages: Vec<_> = report.messages().iter().map(ToString::to_string).collect();
            messages.join("\n")
        })
    }

    #[track_caller]
    fn refused(text: &str, expected: &str) {
        assert_eq!(read(text).unwrap_err(), expected);
    }

    #[test]
    fn rows_can_have_any_order() {
        let mut lines = Vec::new();
        for (t, x, y, z) in (0..2).flat_map(|t| {
            (0..3).flat_map(move |x| (0..4).flat_map(move |y| (0..2).map(move |z| (t, x, y, z))))
        }) {
            let (x, y, z, t) =
                (f64::from(x) - 1.0, f64::from(y) * 0.1, 2.0 * f64::from(z), f64::from(t) * 5.0);
            lines.push(format!("{t};{x}; {y} {}, {z},{}", x + 10.0 * y, z - t));
        }
        let expected = |grid: &Grid| {
            assert_eq!(grid.axes[0], Axis { first: -1.0, step: 1.0, count: 3 });
            assert!((grid.axes[1].step - 0.1).abs() < 1e-15 && grid.axes[1].count == 4);
            assert_eq!(grid.axes[2], Axis { first: 0.0, step: 2.0, count: 2 });
            assert_eq!(grid.times, Axis { first: 0.0, step: 5.0, count: 2 });
            for (number, found) in grid.velocities.iter().enumerate() {
                let [x, y] = [(0, number % 3), (1, number / 3 % 4)]
                    .map(|(axis, place)| grid.axes[axis].place(place));
                let (z, t) = (grid.axes[2].place(number / 12 % 2), grid.times.place(number / 24));
                let wanted = Vec3::new(x + 10.0 * y, 0.0, z - t);
                assert!((*found - wanted).norm() < 1e-14, "{number}: {found:?} {wanted:?}");
            }
        };
        let text = |lines: &[String]| format!("# made by us\n\nT x y u z W\n{}", lines.join("\n"));
        let forward = read(&text(&lines)).unwrap();
        expected(&forward);
        lines.reverse();
        lines.swap(3, 17);
        assert_eq!(read(&text(&lines)).unwrap(), forward);
    }

    #[test]
    fn rounded_places_are_evenly_spaced() {
        let grid = read("x u\r\n0 1\r\n0.33 2\r\n0.67 3\r\n1 4\r\n").unwrap();
        assert_eq!(grid.axes[0].count, 4);
        let grid = read("x,y,u\n0.3,0,1\n0.30000000000000004,1,2\n0.1,0,3\n0.1,1,4").unwrap();
        assert_eq!(grid.axes[0].count, 2);
        // A single place is the same wind everywhere.
        assert_eq!(read("z v\n5 1").unwrap().velocities[..], [Vec3::new(0.0, 1.0, 0.0)]);
    }

    #[test]
    fn mistakes_have_a_place() {
        refused("", "w.csv: error: the file is empty");
        refused("x u", "w.csv: error: the file has a heading, but no rows");
        refused(
            "0 1\n1 2",
            "w.csv:1:1: error: the first line must name the columns, which can be t, x, y, z, u, v \
             and w, and not '0'",
        );
        refused("x u x\n", "w.csv:1:5: error: the column 'x' is there twice");
        refused(
            "x y\n1 2",
            "w.csv:1:1: error: the columns need at least one of t, x, y and z, and one of u, v and \
             w",
        );
        refused(
            "x u\n1\n2 nan\n3 4 5\n1e10 2",
            "w.csv:2:1: error: this row has 1 of 2 numbers\n\
             w.csv:3:3: error: 'nan' is not a number\n\
             w.csv:4:5: error: this row has more than 2 numbers\n\
             w.csv:5:1: error: '1e10' is too large",
        );
        refused(
            "x u\n0 1\n1 1\n3.5 1\n5 1",
            "w.csv:3:1: error: x = 1 does not fit: the places along x must be evenly spaced, which \
             would be every 1.6666666666666667",
        );
        refused("x u\n0 1\n1 1\n0 2", "w.csv:4:1: error: line 2 has the same place already");
        refused(
            "x y u\n0 0 1\n1 0 1\n0 2 1",
            "w.csv: error: the file has 3 places, but the grid of its 2 x, 2 y, 1 z and 1 t has 4; \
             there is none at x = 1, y = 2, z = 0, t = 0",
        );
    }

    #[test]
    fn damaged_files_end_soon() {
        let text = format!("x u\n{}", "a b\n".repeat(10_000));
        assert_eq!(read(&text).unwrap_err().lines().count(), MAX_MISTAKES + 1);
        let mut report = Report::default();
        assert!(parse(b"x u\n\xff\xfe 1", "w.csv", 10, &mut report).is_none());
        // Places on a diagonal would need a grid with the square of them.
        let rows: Vec<_> = (0..900).map(|at| format!("{at} {at} {at} 1")).collect();
        assert!(
            read(&format!("x y z u\n{}", rows.join("\n"))).unwrap_err().contains("has 729000000")
        );
        let text = (0..1001).map(|at| format!("{at} 1")).collect::<Vec<_>>();
        assert!(
            read(&format!("x u\n{}", text.join("\n")))
                .unwrap_err()
                .contains("1002:1: error: all wind")
        );
    }
}
