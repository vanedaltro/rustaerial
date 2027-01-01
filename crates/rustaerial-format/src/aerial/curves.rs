//! Reads propeller data: thrust and power coefficients over the advance ratio.
//!
//! Three kinds of files have the same structure, so one reader takes them all:
//!
//! - rows of two numbers and nothing else;
//! - rows below a heading that names the columns, such as `J CT CP eta` in the
//!   propeller database of the University of Illinois;
//! - the performance files of APC. They begin with some text. A line such as
//!   `PROP RPM = 1000`, a heading, and a line with units then stand before each of
//!   many tables.
//!
//! All coefficients have no unit and mean the same everywhere. Columns that have
//! one, such as thrust in pounds, are not read.

use std::collections::HashSet;

use super::units::{RPM, short};
use crate::report::{Message, Place, Report};

/// After so many mistakes, a file is no such file, or damaged everywhere.
const MAX_MISTAKES: usize = 20;

/// Which coefficient.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Coefficient {
    Thrust,
    Power,
}

/// The coefficients at one speed of the propeller.
#[derive(Debug, Default)]
pub(super) struct Curves {
    /// The speed in turns per minute, if the file tells it.
    pub rpm: Option<f64>,
    columns: Option<Columns>,
    /// Advance ratio, thrust and power. What the file does not have is zero.
    rows: Vec<[f64; 3]>,
    /// The number of the line with an incomplete row, and the line.
    incomplete: Option<(usize, String)>,
}

/// Which column has what.
#[derive(Clone, Copy, Debug)]
struct Columns {
    ratio: usize,
    thrust: Option<usize>,
    power: Option<usize>,
    count: usize,
}

impl Columns {
    /// Without a heading, the second number is whatever the model says.
    const PLAIN: Self = Self { ratio: 0, thrust: Some(1), power: Some(1), count: 2 };

    /// The columns that a heading names. `None` if the line is no heading.
    fn named(line: &str) -> Option<Self> {
        let names: Vec<_> = cells(line).map(|(_, name)| name).collect();
        let find = |name: &str| names.iter().position(|other| other.eq_ignore_ascii_case(name));
        let (ratio, thrust, power) = (find("J")?, find("CT"), find("CP"));
        thrust.or(power)?;
        Some(Self { ratio, thrust, power, count: names.len() })
    }

    fn of(&self, coefficient: Coefficient) -> Option<usize> {
        match coefficient {
            Coefficient::Thrust => self.thrust,
            Coefficient::Power => self.power,
        }
    }
}

impl Curves {
    /// The speed in rad/s.
    pub(super) fn speed(&self) -> Option<f64> {
        self.rpm.map(|rpm| rpm * RPM)
    }

    pub(super) fn has(&self, coefficient: Coefficient) -> bool {
        self.columns.is_some_and(|columns| columns.of(coefficient).is_some())
    }

    pub(super) fn len(&self) -> usize {
        self.rows.len()
    }

    /// Pairs of advance ratio and coefficient.
    pub(super) fn points(&self, coefficient: Coefficient) -> Vec<[f64; 2]> {
        let value = |[_, thrust, power]: &[f64; 3]| match coefficient {
            Coefficient::Thrust => *thrust,
            Coefficient::Power => *power,
        };
        self.rows.iter().map(|row| [row[0], value(row)]).collect()
    }
}

/// Reads a file with at most `room` rows. Its tables are sorted by their speed. `None` if something is wrong with it,
/// which is then reported.
pub(super) fn parse(
    content: &[u8],
    path: &str,
    room: usize,
    report: &mut Report,
) -> Option<Vec<Curves>> {
    let text = String::from_utf8_lossy(content);
    let text = text.trim_start_matches('\u{feff}');
    let lines = text.lines().enumerate().map(|(number, line)| (number + 1, line));
    let lines = lines.filter(|(_, line)| !line.trim().is_empty() && !line.trim().starts_with('#'));
    // Text before the first heading says what the file is about.
    let has_heading = lines.clone().any(|(_, line)| Columns::named(line).is_some());
    let columns = (!has_heading).then_some(Columns::PLAIN);
    let mut parser = Parser {
        path,
        report,
        room,
        tables: Vec::new(),
        now: Curves { columns, ..Curves::default() },
        mistakes: 0,
    };
    if !has_heading
        && let Some((number, line)) = lines.clone().next()
        && let Some((at, cell)) = cells(line).next()
        && cell.parse::<f64>().is_err()
    {
        // It can be any other file, so its lines are of no interest.
        let text = "a table has a heading with 'J', and with 'CT' or 'CP', or only rows with two \
                    numbers";
        parser.mistake(number, line, at, text);
        return None;
    }
    for (number, line) in lines {
        parser.line(number, line);
        if parser.mistakes >= MAX_MISTAKES {
            return None;
        }
    }
    parser.finish();
    (parser.mistakes == 0).then_some(parser.tables)
}

/// The cells of a line, each with the position of its first letter in it.
pub(super) fn cells(line: &str) -> impl Iterator<Item = (usize, &str)> {
    let is_between = |c: char| c.is_whitespace() || c == ',' || c == ';';
    line.split(is_between).filter(|cell| !cell.is_empty()).map(move |cell| {
        // Both are parts of the same text.
        (cell.as_ptr() as usize - line.as_ptr() as usize, cell)
    })
}

/// What stands behind `PROP RPM =`, if the line begins with that.
fn rpm_in(line: &str) -> Option<&str> {
    let (name, value) = line.split_once('=')?;
    let mut words = name.split_ascii_whitespace();
    let is_name = words.next()?.eq_ignore_ascii_case("PROP")
        && words.next()?.eq_ignore_ascii_case("RPM")
        && words.next().is_none();
    is_name.then_some(value.trim())
}

struct Parser<'p> {
    path: &'p str,
    report: &'p mut Report,
    /// How many rows may still come.
    room: usize,
    tables: Vec<Curves>,
    now: Curves,
    mistakes: usize,
}

impl Parser<'_> {
    /// Reports a mistake at the byte `at` of a line. Line 0 is the whole file.
    fn mistake(&mut self, number: usize, line: &str, at: usize, text: impl Into<String>) {
        let mut place = Place::whole_file(self.path);
        if number > 0 {
            let column = line[..at].chars().count() + 1;
            place.line = u32::try_from(number).unwrap_or(u32::MAX);
            place.column = u32::try_from(column).unwrap_or(u32::MAX);
        }
        self.mistakes += 1;
        self.report.add(Message::error(place, text));
        if self.mistakes == MAX_MISTAKES {
            let place = Place::whole_file(self.path);
            let text = "the rest of the file is not read after so many mistakes";
            self.report.add(Message::error(place, text));
        }
    }

    fn line(&mut self, number: usize, line: &str) {
        let start = line.len() - line.trim_start().len();
        if let Some(value) = rpm_in(line) {
            self.end_table();
            let rpm = value.parse().ok().filter(|rpm: &f64| rpm.is_finite() && *rpm > 0.0);
            if rpm.is_none() {
                self.mistake(number, line, start, "the speed must be a number greater than 0");
            }
            // The rest of the table is read all the same, for its mistakes.
            self.now.rpm = rpm.or(Some(0.0));
            return;
        }
        if let Some(columns) = Columns::named(line) {
            if self.now.columns.is_some() {
                let text = "a second heading, without a line 'PROP RPM = ...' before it";
                self.mistake(number, line, start, text);
            }
            self.now.columns = Some(columns);
            return;
        }
        let Some(columns) = self.now.columns else {
            if self.now.rpm.is_some() {
                let text = "expected a heading with 'J', and with 'CT' or 'CP'";
                self.mistake(number, line, start, text);
                // One message is enough for this table.
                self.now.columns = Some(Columns { count: 0, ..Columns::PLAIN });
            }
            return;
        };
        // Units are in brackets below the names.
        let is_units = self.now.rows.is_empty() && line[start..].starts_with('(');
        if !is_units && columns.count > 0 {
            self.row(number, line, columns);
        }
    }

    fn row(&mut self, number: usize, line: &str, columns: Columns) {
        if let Some((number, line)) = self.now.incomplete.take() {
            self.report_incomplete(number, &line, columns);
        }
        let start = line.len() - line.trim_start().len();
        let all: Vec<_> = cells(line).take(columns.count + 1).collect();
        if all.len() < columns.count {
            // Where a calculation of APC gave nothing, the last row ends before the
            // coefficients.
            let first = columns.thrust.into_iter().chain(columns.power).min();
            let is_early = first.is_some_and(|first| all.len() <= first);
            let are_numbers = all.iter().all(|(_, cell)| cell.parse::<f64>().is_ok());
            if self.now.rpm.is_some() && is_early && are_numbers {
                self.now.incomplete = Some((number, line.to_owned()));
            } else {
                self.report_incomplete(number, line, columns);
            }
            return;
        }
        if all.len() > columns.count {
            let text = format!("this row has more than the {} values that it needs", columns.count);
            self.mistake(number, line, start, text);
            return;
        }
        let mut row = [0.0; 3];
        let wanted = [Some(columns.ratio), columns.thrust, columns.power];
        for (value, column) in row.iter_mut().zip(wanted) {
            let Some((at, cell)) = column.and_then(|column| all.get(column)) else { continue };
            match cell.parse::<f64>() {
                Ok(number) if number.is_finite() => *value = number,
                _ => {
                    self.mistake(number, line, *at, format!("'{}' is not a number", short(cell)));
                    return;
                }
            }
        }
        if self.now.rows.last().is_some_and(|before| before[0] >= row[0]) {
            let text = "the advance ratio must be larger than in the row before";
            self.mistake(number, line, all[columns.ratio].0, text);
            return;
        }
        if self.room == 0 {
            self.mistake(number, line, start, "the tables of the model have too many rows");
            self.mistakes = MAX_MISTAKES;
            return;
        }
        self.room -= 1;
        self.now.rows.push(row);
    }

    fn report_incomplete(&mut self, number: usize, line: &str, columns: Columns) {
        let start = line.len() - line.trim_start().len();
        let (found, needs) = (cells(line).count(), columns.count);
        self.mistake(number, line, start, format!("this row has {found} of {needs} values"));
    }

    /// Puts a table to the others. What is before the first speed is none if it is
    /// only text.
    fn end_table(&mut self) {
        let table = std::mem::take(&mut self.now);
        if table.rpm.is_some() || table.columns.is_some() {
            if table.rows.is_empty() && self.mistakes == 0 {
                let which = table.rpm.map_or(String::new(), |rpm| format!(" for {rpm} rpm"));
                self.mistake(0, "", 0, format!("the table{which} has no rows"));
            }
            self.tables.push(table);
        }
    }

    fn finish(&mut self) {
        self.end_table();
        if self.mistakes > 0 || self.tables.len() == 1 {
            return;
        }
        let mut speeds = HashSet::new();
        for index in 0..self.tables.len() {
            let text = match self.tables[index].rpm {
                None => "only some of the tables have a line 'PROP RPM = ...'".to_owned(),
                Some(rpm) if !speeds.insert(rpm.to_bits()) => {
                    format!("there are two tables for {rpm} rpm")
                }
                Some(_) => continue,
            };
            self.mistake(0, "", 0, text);
            return;
        }
        self.tables.sort_by(|a, b| a.rpm.unwrap_or_default().total_cmp(&b.rpm.unwrap_or_default()));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(text: &str) -> Result<Vec<Curves>, String> {
        let mut report = Report::default();
        let found = parse(text.as_bytes(), "p.dat", 1000, &mut report);
        assert_eq!(found.is_none(), report.has_errors());
        found.ok_or_else(|| report.to_string())
    }

    /// Written by us in the form of the files on apcprop.com, with rows of the 10x5E of
    /// 22 September 2022 (`PER3_10x5E.dat`): five of 60, without most columns. What
    /// stands instead of the efficiency and the power is ours.
    const APC: &str = "         10x5E                    (10x5E.dat)      \r\n\
        \x20        ====== PERFORMANCE DATA (versus advance ratio and MPH) ======\r\n\
        \r\n\
        \x20        J=V/nD (advance ratio)\r\n\
        \x20        PROP RPM =       5000   \r\n\
        \r\n\
        \x20        V          J           Pe         Ct          Cp          PWR\r\n\
        \x20      (mph)     (Adv_Ratio)     -          -           -          (Hp)\r\n\
        \x20       0.00      0.0000      0.0000      0.1006      0.0376      0.038\r\n\
        \x20      16.71      0.3530      -NaN        0.0560      0.0334      ****\r\n\
        \x20      30.29      0.6398      0.0024      0.0000      0.0111      0.011\r\n\
        \r\n\
        \r\n\
        \x20        PROP RPM =      21000   \r\n\
        \r\n\
        \x20        V          J           Pe         Ct          Cp          PWR\r\n\
        \x20      (mph)     (Adv_Ratio)     -          -           -          (Hp)\r\n\
        \x20     124.19      0.6245      0.1995      0.0033      0.0102      0.761\r\n\
        \x20     128.62      0.6468\r\n\r\n";

    #[test]
    fn apc_files_have_a_table_for_each_speed() {
        let found = read(APC).unwrap();
        let speeds: Vec<_> = found.iter().map(|table| table.rpm).collect();
        assert_eq!(speeds, [Some(5000.0), Some(21000.0)]);
        let expected = [[0.0, 0.1006], [0.3530, 0.0560], [0.6398, 0.0]];
        assert_eq!(found[0].points(Coefficient::Thrust), expected);
        let expected = [[0.0, 0.0376], [0.3530, 0.0334], [0.6398, 0.0111]];
        assert_eq!(found[0].points(Coefficient::Power), expected);
        // The last row has no coefficients.
        assert_eq!(found[1].points(Coefficient::Power), [[0.6245, 0.0102]]);
        // 60 turns per minute are one per second.
        assert_eq!(read("PROP RPM=60\nJ CT\n0 1").unwrap()[0].speed(), Some(std::f64::consts::TAU));
    }

    #[test]
    fn other_tables_have_a_heading_or_only_numbers() {
        for text in [
            "J       CT       CP       eta\n0.1   0.2   0.3   0.4\n0.5   0.6   0.7   0.8\n",
            "\u{feff}# ours\ncp; j; ct\r\n0.3;0.1;0.2\r\n 0.7 ;0.5; 0.6",
            "tested in 2010\nCP,CT,J\n0.3,0.2,0.1\n\n# here\n0.7,0.6,0.5\n",
        ] {
            let [table] = &read(text).unwrap()[..] else { panic!("{text}") };
            assert_eq!(table.points(Coefficient::Thrust), [[0.1, 0.2], [0.5, 0.6]], "{text}");
            assert_eq!(table.points(Coefficient::Power), [[0.1, 0.3], [0.5, 0.7]], "{text}");
        }
        // A heading in a comment, as `numpy.savetxt` writes it, is only a comment.
        for text in ["0,0.1\n0.5,0.05", "# J CT\n0 0.1\n0.5 0.05\n", "0 0.1\n # J,CP\n0.5 0.05"] {
            let [table] = &read(text).unwrap()[..] else { panic!("{text}") };
            assert_eq!(table.points(Coefficient::Thrust), [[0.0, 0.1], [0.5, 0.05]], "{text}");
            assert_eq!(table.points(Coefficient::Thrust), table.points(Coefficient::Power));
        }
        let [table] = &read("J CP\n0 1").unwrap()[..] else { panic!() };
        assert!(table.has(Coefficient::Power) && !table.has(Coefficient::Thrust));
    }

    #[test]
    fn tables_are_sorted_by_speed() {
        let text = [300, 100, 200].map(|rpm| format!("PROP RPM = {rpm}\nJ CT\n0 {rpm}\n"));
        let speeds =
            read(&text.concat()).unwrap().iter().map(|table| table.rpm).collect::<Vec<_>>();
        assert_eq!(speeds, [Some(100.0), Some(200.0), Some(300.0)]);
    }

    #[test]
    fn mistakes_have_their_place() {
        let number = |cell| format!("'{cell}' is not a number");
        let ratio = "the advance ratio must be larger than in the row before".to_owned();
        for (text, place, expected) in [
            ("", "p.dat", "the table has no rows".into()),
            ("J CT\n", "p.dat", "the table has no rows".into()),
            ("0 0.1\n0.1 x", "p.dat:2:5", number("x")),
            ("0 0.1\n0.1 nan", "p.dat:2:5", number("nan")),
            ("0 0.1\n0.1 1e999", "p.dat:2:5", number("1e999")),
            ("0 0.1\n  0 0.2", "p.dat:2:3", ratio),
            ("0 0.1 3", "p.dat:1:1", "this row has more than the 2 values that it needs".into()),
            // A decimal comma, and a value left out between two others.
            ("0,1;0,5", "p.dat:1:1", "this row has more than the 2 values that it needs".into()),
            ("J,CT,CP\n0,,1", "p.dat:2:1", "this row has 2 of 3 values".into()),
            ("# ours\nJ,C_T\n0,0.1\n1,x", "p.dat:2:1", {
                "a table has a heading with 'J', and with 'CT' or 'CP', or only rows with two \
                 numbers"
                    .into()
            }),
            ("J CT\n0 1\nend", "p.dat:3:1", "this row has 1 of 2 values".into()),
            ("J CT\n0 1\nJ CP\n", "p.dat:3:1", {
                "a second heading, without a line 'PROP RPM = ...' before it".into()
            }),
            ("PROP RPM = x\nJ CT\n0 1", "p.dat:1:1", {
                "the speed must be a number greater than 0".into()
            }),
            ("J CT\n0 1\nPROP RPM = 1\n0 1", "p.dat:4:1", {
                "expected a heading with 'J', and with 'CT' or 'CP'".into()
            }),
            ("PROP RPM = 1\nJ CT\nPROP RPM = 2\nJ CT\n0 1", "p.dat", {
                "the table for 1 rpm has no rows".into()
            }),
            ("PROP RPM = 1\nJ CT\n0 1\nPROP RPM = 1\nJ CT\n0 1", "p.dat", {
                "there are two tables for 1 rpm".into()
            }),
            ("J CT\n0 1\nPROP RPM = 1\nJ CT\n0 1", "p.dat", {
                "only some of the tables have a line 'PROP RPM = ...'".into()
            }),
            // Only the last row can end early.
            ("PROP RPM = 1\nV J CT\n0 0 1\n1 1\n2 2 1", "p.dat:4:1", {
                "this row has 2 of 3 values".into()
            }),
            ("PROP RPM = 1\nV J CT\n0 0 1\nend", "p.dat:4:1", "this row has 1 of 3 values".into()),
            ("\u{e9} J CT\nx 0 1\n\u{e9} y 1", "p.dat:3:3", number("y")),
        ] {
            let expected = format!("{place}: error: {expected}");
            assert_eq!(read(text).map(|_| ()), Err(expected), "{text}");
        }
        // Without the line for a speed, every row must be complete.
        assert!(read("V J CT\n0 0 1\n1 1").is_err());
    }

    #[test]
    fn damaged_files_do_not_fill_the_report() {
        let error = read(&"1 b\n".repeat(100_000)).unwrap_err();
        assert_eq!(error.lines().count(), MAX_MISTAKES + 1, "{error}");
        let rows: Vec<_> = (0..1001).map(|row| format!("{row} 1")).collect();
        let error = read(&rows.join("\n")).unwrap_err();
        assert_eq!(error, "p.dat:1001:1: error: the tables of the model have too many rows");
        let noise: Vec<u8> = (0..=255).cycle().take(100_000).collect();
        assert!(parse(&noise, "", 1000, &mut Report::default()).is_none());
    }
}
