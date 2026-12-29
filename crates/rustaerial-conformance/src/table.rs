//! Reads the CSV files that hold reference results.

/// Signals sampled at the same times.
#[derive(Debug, PartialEq)]
pub struct Table {
    /// The time of each sample, strictly increasing.
    pub times: Vec<f64>,
    /// Name and values of each signal, in the order of the file.
    pub signals: Vec<(String, Vec<f64>)>,
}

impl Table {
    /// Parses a header `time,<signal>,...` and rows of finite numbers.
    ///
    /// Our own script writes these files, so quotes, spaces and empty lines
    /// are errors: they mean that something else changed the file.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut lines = text.lines();
        let header = lines.next().ok_or("the file is empty")?;
        // A number that lost its last digits still reads as a number.
        if !text.ends_with('\n') {
            return Err("the last line has no line ending, so the file may be cut off".to_owned());
        }
        let mut names = header.split(',');
        if names.next() != Some("time") {
            return Err("line 1: the first column must be `time`".to_owned());
        }
        let mut signals: Vec<(String, Vec<f64>)> = Vec::new();
        for name in names {
            if name.is_empty() || name.trim() != name {
                return Err(format!("line 1: `{name}` is not a signal name"));
            }
            if name == "time" || signals.iter().any(|(known, _)| known == name) {
                return Err(format!("line 1: column `{name}` appears twice"));
            }
            signals.push((name.to_owned(), Vec::new()));
        }
        if signals.is_empty() {
            return Err("line 1: there is no signal beside `time`".to_owned());
        }

        let mut times: Vec<f64> = Vec::new();
        for (index, line) in lines.enumerate() {
            let number = index + 2;
            let row = line
                .split(',')
                .map(finite)
                .collect::<Result<Vec<f64>, String>>()
                .map_err(|e| format!("line {number}: {e}"))?;
            if row.len() != signals.len() + 1 {
                return Err(format!(
                    "line {number}: {} values for {} columns",
                    row.len(),
                    signals.len() + 1
                ));
            }
            if let Some(&last) = times.last()
                && row[0] <= last
            {
                return Err(format!(
                    "line {number}: time {} does not increase after {last}",
                    row[0]
                ));
            }
            times.push(row[0]);
            for ((_, values), value) in signals.iter_mut().zip(&row[1..]) {
                values.push(*value);
            }
        }
        if times.is_empty() {
            return Err("there are no samples".to_owned());
        }
        Ok(Self { times, signals })
    }
}

fn finite(text: &str) -> Result<f64, String> {
    match text.parse::<f64>() {
        Ok(value) if value.is_finite() => Ok(value),
        Ok(_) => Err(format!("`{text}` is not a finite number")),
        Err(_) => Err(format!("`{text}` is not a number")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_columns_in_file_order() {
        let table = Table::parse("time,b,a\n0,1,-2\n5e-1,1.5,3\n").unwrap();
        assert_eq!(table.times, [0.0, 0.5]);
        assert_eq!(table.signals[0], ("b".to_owned(), vec![1.0, 1.5]));
        assert_eq!(table.signals[1], ("a".to_owned(), vec![-2.0, 3.0]));
    }

    #[test]
    fn accepts_windows_line_endings() {
        assert_eq!(Table::parse("time,a\r\n0,1\r\n"), Table::parse("time,a\n0,1\n"));
    }

    #[test]
    fn rejects_bad_files_and_says_where() {
        for (text, message) in [
            ("", "empty"),
            ("\n", "first column"),
            ("time,a\n0,1.25\n1,1.2", "cut off"),
            ("t,a\n0,1\n", "first column"),
            ("time\n0\n", "no signal"),
            ("time,\n0,1\n", "not a signal name"),
            ("time, a\n0,1\n", "not a signal name"),
            ("time,a,a\n0,1,1\n", "`a` appears twice"),
            ("time,time\n0,1\n", "`time` appears twice"),
            ("time,a\n", "no samples"),
            ("time,a\n0,1\n1\n", "line 3: 1 values for 2 columns"),
            ("time,a\n0,1,2\n", "line 2: 3 values for 2 columns"),
            ("time,a\n0,x\n", "line 2: `x` is not a number"),
            ("time,a\n0,\n", "line 2: `` is not a number"),
            ("time,a\n0,1\n\n1,1\n", "line 3: `` is not a number"),
            ("time,a\n0,nan\n", "line 2: `nan` is not a finite"),
            ("time,a\ninf,1\n", "line 2: `inf` is not a finite"),
            ("time,a\n0,1e999\n", "line 2: `1e999` is not a finite"),
            ("time,a\n0,1\n0,1\n", "line 3: time 0 does not increase after 0"),
            ("time,a\n1,1\n0,1\n", "line 3: time 0 does not increase after 1"),
        ] {
            let error = Table::parse(text).unwrap_err();
            assert!(error.contains(message), "{text:?} gave {error:?}");
        }
    }
}
