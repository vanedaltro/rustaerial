//! The view as lines made of characters. It needs no graphics card.

use rustaerial_live::drawing::{Sketch, Tone};
use termite::Size;

use crate::paper::Paper;
use crate::theme::Ink;

/// The dots in a character: two next to each other, four below each other. That makes them
/// squares in most fonts, whose characters are twice as high as wide.
const ACROSS: u32 = 2;
const DOWN: u32 = 4;

/// Which characters there are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signs {
    /// Those with up to eight dots. Every font for terminals has them, but the console of Linux
    /// does not.
    Braille,
    /// Those of a typewriter.
    Plain,
}

/// How many dots a part of the terminal has.
pub fn dots(size: Size) -> [u32; 2] {
    [u32::from(size.columns) * ACROSS, u32::from(size.rows) * DOWN]
}

/// Writes a sketch of just the right size, from this row on.
pub fn write(sketch: &Sketch, signs: Signs, top: u16, paper: &mut Paper) {
    let Size { columns, rows } = paper.size();
    let mut sign = [0; 4];
    for (row, column) in (top..rows).flat_map(|row| (0..columns).map(move |it| (row, it))) {
        let (left, above) = (u32::from(column) * ACROSS, u32::from(row - top) * DOWN);
        let tones: [Tone; 8] = std::array::from_fn(|dot| {
            let dot = u32::try_from(dot).unwrap_or_default();
            sketch.tone(left + dot / DOWN, above + dot % DOWN)
        });
        let tone = tones.into_iter().max().unwrap_or_default();
        // A character has one colour, so a vehicle would melt into the floor behind it.
        let is_seen = |other: Tone| other == tone || other > Tone::Floor;
        let dots = tones.map(|other| other != Tone::Empty && is_seen(other));
        if tone != Tone::Empty {
            let text = match signs {
                Signs::Braille => braille(dots),
                Signs::Plain => plain(dots),
            };
            paper.text(column, row, ink(tone), text.encode_utf8(&mut sign));
        }
    }
}

fn ink(tone: Tone) -> Ink {
    match tone {
        Tone::Empty | Tone::Floor => Ink::Faint,
        Tone::Shape => Ink::Text,
        Tone::Chosen => Ink::Warning,
        Tone::Rotor => Ink::Accent,
        Tone::Trail => Ink::Curve(1),
        // Red, green and blue, as everywhere, where the terminal has them.
        Tone::Axis(0) => Ink::Curve(4),
        Tone::Axis(1) => Ink::Curve(2),
        Tone::Axis(_) => Ink::Curve(5),
        Tone::Mark => Ink::Curve(3),
    }
}

/// The dots are given from top to bottom, first those on the left.
fn braille(dots: [bool; 8]) -> char {
    // Unicode counts them so, because the last row was added later.
    const BITS: [u32; 8] = [0x01, 0x02, 0x04, 0x40, 0x08, 0x10, 0x20, 0x80];
    let bits = BITS.iter().zip(dots).filter(|(_, is_on)| *is_on).map(|(bit, _)| bit);
    char::from_u32(0x2800 + bits.sum::<u32>()).unwrap_or(' ')
}

/// The sign that looks most like the dots.
fn plain(dots: [bool; 8]) -> char {
    let rows: [[bool; 2]; 4] = std::array::from_fn(|row| [dots[row], dots[row + 4]]);
    let count = dots.iter().filter(|is_on| **is_on).count();
    let used = |row: &usize| rows[*row] != [false; 2];
    let (first, last) = ((0..4).find(used).unwrap_or(0), (0..4).rfind(used).unwrap_or(0));
    let columns = [dots[..4].contains(&true), dots[4..].contains(&true)];
    match (last - first, columns) {
        _ if count == 0 => ' ',
        _ if count > 5 => '#',
        (0, _) if count == 1 && last < 3 => '.',
        (0, _) | (1, [true, true]) => {
            if last == 3 {
                '_'
            } else {
                '-'
            }
        }
        (_, [true, false] | [false, true]) => '|',
        _ => {
            // To which side it leans: where its upper and its lower end are.
            let (above, below) = (rows[first], rows[last]);
            match (above, below) {
                ([false, true], [true, false]) => '/',
                ([true, false], [false, true]) => '\\',
                _ => '+',
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dots(rows: [&str; 4]) -> [bool; 8] {
        std::array::from_fn(|dot| rows[dot % 4].as_bytes()[dot / 4] == b'x')
    }

    #[test]
    fn dots_become_the_right_signs() {
        assert_eq!(braille(dots(["x.", "..", "..", ".x"])), '\u{2881}');
        assert_eq!(braille(dots(["xx", "xx", "xx", "xx"])), '\u{28ff}');
        let signs = [
            ('.', ["..", "x.", "..", ".."]),
            ('_', ["..", "..", "..", "xx"]),
            ('-', ["..", "xx", "..", ".."]),
            ('|', [".x", ".x", ".x", ".x"]),
            ('/', [".x", ".x", "x.", "x."]),
            ('\\', ["x.", "x.", ".x", ".x"]),
            ('+', ["x.", "xx", "x.", ".."]),
            ('#', ["xx", "xx", "xx", ".."]),
        ];
        for (sign, rows) in signs {
            assert_eq!(plain(dots(rows)), sign, "{rows:?}");
        }
    }
}
