//! Files that `NumPy` and MATLAB read.
//!
//! - `.npz` is a ZIP archive without compression with an `.npy` file for each array. The formats
//!   are those of `numpy.lib.format` version 1.0 and of PKWARE's APPNOTE, version 2.0.
//! - `.mat` is level 4, which each version of MATLAB, Octave and `SciPy` reads: for each matrix five
//!   whole numbers, its name and its numbers, column after column. The format is in "MAT-File
//!   Format" of `MathWorks`, chapter "Level 4 MAT-File Format".

use super::model::{LinearModel, Matrix, Signal};

/// What is in both files, under its name.
enum Content<'a> {
    Matrix(&'a Matrix),
    Numbers(Vec<f64>),
    Number(f64),
    Words(Vec<&'a str>),
}

/// How many bytes an array has before its header.
const BEFORE: usize = 10;

impl LinearModel {
    /// The model as an `.npz` file for `NumPy`.
    ///
    /// `numpy.load` gives the matrices `A`, `B`, `C` and `D`, the list `drift`, and for states,
    /// inputs and outputs lists with their names, units and values: `state_names`, `state_units`
    /// and `state_values`, and so on. `timestep` is the time from step to step, or zero in
    /// continuous time.
    #[must_use]
    pub fn to_npz(&self) -> Vec<u8> {
        let files = self.contents().into_iter();
        zip(files.map(|(name, content)| (format!("{name}.npy"), npy(&content))))
    }

    /// The model as a `.mat` file for MATLAB, Octave and `SciPy`, with the same names as in
    /// [`to_npz`](Self::to_npz). Lists of numbers are columns, and lists of names have a row for
    /// each, filled up with spaces: `cellstr(state_names)` takes these away.
    /// `ss(A, B, C, D, timestep)` makes a system of it. Letters that are not in ASCII become `?`.
    #[must_use]
    pub fn to_mat(&self) -> Vec<u8> {
        let mut bytes = Vec::new();
        for (name, content) in self.contents() {
            add_matrix(&mut bytes, &name, &content);
        }
        bytes
    }

    fn contents(&self) -> Vec<(String, Content<'_>)> {
        let matrices = [("A", &self.a), ("B", &self.b), ("C", &self.c), ("D", &self.d)];
        let mut all: Vec<_> = matrices
            .into_iter()
            .map(|(name, matrix)| (name.to_owned(), Content::Matrix(matrix)))
            .collect();
        all.push(("timestep".into(), Content::Number(self.timestep.unwrap_or(0.0))));
        all.push(("drift".into(), Content::Numbers(self.drift.clone())));
        for (kind, signals) in
            [("state", &self.states), ("input", &self.inputs), ("output", &self.outputs)]
        {
            let words =
                |word: fn(&Signal) -> &str| Content::Words(signals.iter().map(word).collect());
            all.push((format!("{kind}_names"), words(|signal| &signal.name)));
            all.push((format!("{kind}_units"), words(|signal| &signal.unit)));
            let values = signals.iter().map(|signal| signal.value).collect();
            all.push((format!("{kind}_values"), Content::Numbers(values)));
        }
        all
    }
}

/// An `.npy` file.
fn npy(content: &Content<'_>) -> Vec<u8> {
    let (kind, shape) = match content {
        Content::Matrix(matrix) => {
            ("<f8".to_owned(), format!("({}, {})", matrix.rows(), matrix.columns()))
        }
        Content::Numbers(numbers) => ("<f8".to_owned(), format!("({},)", numbers.len())),
        Content::Number(_) => ("<f8".to_owned(), "()".to_owned()),
        Content::Words(words) => (format!("<U{}", longest(words)), format!("({},)", words.len())),
    };
    let header = format!("{{'descr': '{kind}', 'fortran_order': False, 'shape': {shape}, }}");
    // The numbers begin at a multiple of 64 bytes.
    let length = (BEFORE + header.len() + 1).next_multiple_of(64) - BEFORE;
    let mut bytes = b"\x93NUMPY\x01\x00".to_vec();
    #[expect(clippy::cast_possible_truncation, reason = "it is always far below 64 KiB")]
    bytes.extend((length as u16).to_le_bytes());
    bytes.extend(header.as_bytes());
    bytes.resize(BEFORE + length - 1, b' ');
    bytes.push(b'\n');
    match content {
        Content::Matrix(matrix) => add_numbers(&mut bytes, matrix.values().iter()),
        Content::Numbers(numbers) => add_numbers(&mut bytes, numbers.iter()),
        Content::Number(number) => add_numbers(&mut bytes, [*number].iter()),
        Content::Words(words) => {
            let longest = longest(words);
            for word in words {
                let letters = word.chars().map(u32::from).chain(std::iter::repeat(0));
                letters.take(longest).for_each(|letter| bytes.extend(letter.to_le_bytes()));
            }
        }
    }
    bytes
}

/// The letters of the longest word, and at least one.
fn longest(words: &[&str]) -> usize {
    words.iter().map(|word| word.chars().count()).max().unwrap_or(0).max(1)
}

fn add_numbers<'a>(bytes: &mut Vec<u8>, numbers: impl Iterator<Item = &'a f64>) {
    numbers.for_each(|number| bytes.extend(number.to_le_bytes()));
}

/// A ZIP archive without compression. Linear models have far less than the 4 GiB that it can
/// have: at most 600 states.
#[expect(clippy::cast_possible_truncation, reason = "see above")]
fn zip(files: impl Iterator<Item = (String, Vec<u8>)>) -> Vec<u8> {
    let (mut bytes, mut directory, mut count) = (Vec::new(), Vec::new(), 0_u16);
    for (name, content) in files {
        let start = bytes.len() as u32;
        // Version 2.0, no flags, no compression, and the first day that the format knows, so that
        // the same model gives the same file.
        let mut shared = Vec::new();
        for number in [20_u16, 0, 0, 0, 0x21] {
            shared.extend(number.to_le_bytes());
        }
        for number in [checksum(&content), content.len() as u32, content.len() as u32] {
            shared.extend(number.to_le_bytes());
        }
        // The length of the name, and nothing extra.
        shared.extend((name.len() as u16).to_le_bytes());
        shared.extend(0_u16.to_le_bytes());

        bytes.extend(b"PK\x03\x04");
        bytes.extend(&shared);
        bytes.extend(name.as_bytes());
        bytes.extend(content);

        directory.extend(b"PK\x01\x02");
        directory.extend(20_u16.to_le_bytes());
        directory.extend(&shared);
        // No comment, the first disk, and no attributes.
        directory.extend([0; 10]);
        directory.extend(start.to_le_bytes());
        directory.extend(name.as_bytes());
        count += 1;
    }
    let start = bytes.len() as u32;
    bytes.extend(&directory);
    bytes.extend(b"PK\x05\x06");
    bytes.extend([0; 4]);
    bytes.extend(count.to_le_bytes());
    bytes.extend(count.to_le_bytes());
    bytes.extend((directory.len() as u32).to_le_bytes());
    bytes.extend(start.to_le_bytes());
    bytes.extend([0; 2]);
    bytes
}

/// CRC-32 as ZIP has it.
fn checksum(bytes: &[u8]) -> u32 {
    let mut rest = u32::MAX;
    for byte in bytes {
        rest ^= u32::from(*byte);
        for _ in 0..8 {
            rest = (rest >> 1) ^ (if rest & 1 == 1 { 0xEDB8_8320 } else { 0 });
        }
    }
    !rest
}

/// A matrix of a `.mat` file.
fn add_matrix(bytes: &mut Vec<u8>, name: &str, content: &Content<'_>) {
    // Numbers of 64 bit that begin with the last byte, or letters of one byte.
    let (kind, rows, columns) = match content {
        Content::Matrix(matrix) => (0, matrix.rows(), matrix.columns()),
        Content::Numbers(numbers) => (0, numbers.len(), 1),
        Content::Number(_) => (0, 1, 1),
        Content::Words(words) => (51, words.len(), longest(words)),
    };
    for number in [kind, rows, columns, 0, name.len() + 1] {
        #[expect(clippy::cast_possible_truncation, reason = "at most 600, or a name")]
        bytes.extend((number as u32).to_le_bytes());
    }
    bytes.extend(name.as_bytes());
    bytes.push(0);
    match content {
        Content::Matrix(matrix) => {
            for column in 0..columns {
                add_numbers(bytes, (0..rows).map(|row| &matrix[(row, column)]));
            }
        }
        Content::Numbers(numbers) => add_numbers(bytes, numbers.iter()),
        Content::Number(number) => add_numbers(bytes, [*number].iter()),
        Content::Words(words) => {
            let letter = |word: &&str, at: usize| match word.chars().nth(at) {
                None => b' ',
                Some(letter) => u8::try_from(letter).ok().filter(u8::is_ascii).unwrap_or(b'?'),
            };
            (0..columns).for_each(|at| bytes.extend(words.iter().map(|word| letter(word, at))));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_checksum_is_that_of_zip() {
        // The value that the description of the checksum gives for this text.
        assert_eq!(checksum(b"123456789"), 0xCBF4_3926);
    }

    #[test]
    fn a_matrix_goes_column_after_column() {
        let mut matrix = Matrix::zero(2, 2);
        matrix[(0, 1)] = 1.0;
        let mut bytes = Vec::new();
        add_matrix(&mut bytes, "A", &Content::Matrix(&matrix));
        let header = [0, 2, 2, 0, 2].map(u32::to_le_bytes).concat();
        assert_eq!(bytes[..20], header);
        assert_eq!(bytes[20..22], *b"A\0");
        let numbers = [0.0, 0.0, 1.0, 0.0].map(f64::to_le_bytes).concat();
        assert_eq!(bytes[22..], numbers);
        bytes.clear();
        add_matrix(&mut bytes, "n", &Content::Words(vec!["ab", "°"]));
        assert_eq!(bytes[..20], [51, 2, 2, 0, 2].map(u32::to_le_bytes).concat());
        assert_eq!(bytes[22..], *b"a?b ");
    }
}
