use std::fmt::Write;
use std::io;

use super::file::GrowingFile;

/// Text, with one line for each row.
#[derive(Debug)]
pub(super) struct Csv {
    file: GrowingFile,
    /// Whole lines that are not in the file yet.
    lines: String,
}

/// So much is written at once.
const BUFFER: usize = 1 << 16;

impl Csv {
    pub fn new(file: GrowingFile, columns: &[String]) -> io::Result<Self> {
        let columns: Vec<String> = columns.iter().map(|name| quoted(name)).collect();
        let mut csv = Self { file, lines: columns.join(",") + "\n" };
        csv.flush()?;
        Ok(csv)
    }

    pub fn add(&mut self, time: f64, copy: usize, numbers: &[f64]) -> io::Result<()> {
        // This form has all digits, so that reading gives the same number, and is short
        // for very small and large ones. Writing into a text cannot fail.
        let _ = write!(self.lines, "{time:?},{copy}");
        for number in numbers {
            let _ = write!(self.lines, ",{number:?}");
        }
        self.lines.push('\n');
        if self.lines.len() < BUFFER { Ok(()) } else { self.flush() }
    }

    pub fn flush(&mut self) -> io::Result<()> {
        if !self.lines.is_empty() {
            self.file.append(self.lines.as_bytes(), Vec::new())?;
            self.lines.clear();
        }
        Ok(())
    }
}

/// As in RFC 4180.
fn quoted(name: &str) -> String {
    if name.contains([',', '"']) {
        format!("\"{}\"", name.replace('"', "\"\""))
    } else {
        name.to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_with_commas_stay_one_column() {
        assert_eq!(quoted("a/b [m]"), "a/b [m]");
        assert_eq!(quoted("a,b"), "\"a,b\"");
        assert_eq!(quoted("a\"b"), "\"a\"\"b\"");
    }
}
