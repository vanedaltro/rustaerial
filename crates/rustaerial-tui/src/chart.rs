//! Curves with numbers beside them, made of dots. Each character has two by four of them.

use rustaerial_live::plots::{rounded_out, share, tick_text, ticks};

use crate::paper::{Paper, width};
use crate::text::whole;
use crate::theme::Ink;

/// Room on the right for the number of a curve.
const RIGHT: u16 = 2;
/// A little more than what rounding does. What is exactly between two dots is then on the same
/// side on every machine.
const ROUNDING: f64 = 1e-6;

/// An area of a [`Paper`] for some curves over time.
pub struct Chart {
    /// The first column and row of the curves, and how many columns they have.
    pub left: u16,
    top: u16,
    pub columns: u16,
    times: [f64; 2],
    values: [f64; 2],
    /// The numbers on the left.
    labels: Vec<(f64, String)>,
    dots: Dots,
}

impl Chart {
    /// An empty one that goes over the whole width, with this many rows for curves and one more
    /// for the times. `None` if that is too little.
    pub fn new(
        columns: u16,
        [top, rows]: [u16; 2],
        times: [f64; 2],
        values: [f64; 2],
    ) -> Option<Self> {
        let wanted = usize::from(rows / 2).clamp(1, 6);
        let values = rounded_out(values, wanted);
        let (lines, decimals) = ticks(values, wanted);
        let labels: Vec<_> =
            lines.into_iter().map(|value| (value, label(value, decimals))).collect();
        let left = labels.iter().map(|(_, label)| width(label)).max().unwrap_or(0) + 2;
        let columns = columns.saturating_sub(left + RIGHT);
        let dots = Dots::new(columns, rows);
        (columns >= 4 && rows > 0).then_some(Self {
            left,
            top,
            columns,
            times,
            values,
            labels,
            dots,
        })
    }

    /// The dot for a time and a value.
    fn place(&self, [time, value]: [f64; 2]) -> [i64; 2] {
        [self.dots.across(share(self.times, time)), self.dots.up(share(self.values, value))]
    }

    /// The column of the paper with this time, or the nearest one.
    pub fn column(&self, time: f64) -> u16 {
        let dot = self.dots.across(share(self.times, time));
        self.left + u16::try_from(dot.max(0) / 2).unwrap_or(0).min(self.columns - 1)
    }

    /// The row of the paper with this value.
    pub fn row(&self, value: f64) -> u16 {
        self.top + self.dots.row(self.dots.up(share(self.values, value)))
    }

    /// Adds a line through these points.
    pub fn line(&mut self, points: &[[f64; 2]], color: usize) {
        let Some(first) = points.first() else { return };
        let mut last = self.place(*first);
        for point in points {
            let next = self.place(*point);
            self.dots.line(last, next, color);
            last = next;
        }
    }

    pub fn write_curves(&self, paper: &mut Paper) {
        self.dots.write(paper, [self.left, self.top]);
    }

    /// Writes the numbers on the left and the times below.
    pub fn write_axes(&self, paper: &mut Paper) {
        for (value, label) in &self.labels {
            paper.text_before(self.left - 1, self.row(*value), Ink::Faint, label);
        }
        let (times, decimals) = ticks(self.times, usize::from(self.columns / 9).clamp(1, 12));
        // One that would touch the last is left out.
        let mut free = 0;
        for time in times {
            let label = format!("{} s", tick_text(time, decimals));
            let start = self.column(time).saturating_sub(width(&label) / 2);
            if start >= free && start + width(&label) <= paper.size().columns {
                let row = self.top + self.dots.rows;
                free = paper.text(start, row, Ink::Faint, &label) + 1;
            }
        }
    }
}

/// Large numbers have a space between thousands, as everywhere else.
fn label(value: f64, decimals: usize) -> String {
    if decimals == 0 && value >= 10_000.0 { whole(Some(value)) } else { tick_text(value, decimals) }
}

/// A picture of dots. Each character has the colour of the last curve that goes through it.
struct Dots {
    columns: u16,
    rows: u16,
    cells: Vec<(u8, usize)>,
}

impl Dots {
    fn new(columns: u16, rows: u16) -> Self {
        let cells = vec![(0, 0); usize::from(columns) * usize::from(rows)];
        Self { columns, rows, cells }
    }

    /// The dot at a share of the width. Those outside are kept near, so that a line that
    /// leaves keeps about its direction, but is not endless.
    fn across(&self, share: f64) -> i64 {
        dot(share, 2 * i64::from(self.columns))
    }

    /// The dot at a share of the height, counted from the top.
    fn up(&self, share: f64) -> i64 {
        let height = 4 * i64::from(self.rows);
        height - 1 - dot(share, height)
    }

    /// The row of characters with this dot.
    fn row(&self, dot: i64) -> u16 {
        u16::try_from(dot.max(0) / 4).unwrap_or(0).min(self.rows.saturating_sub(1))
    }

    fn set(&mut self, [x, y]: [i64; 2], color: usize) {
        // Which of the eight bits a dot is, by its column and row in the character.
        const BITS: [[u8; 4]; 2] = [[0x01, 0x02, 0x04, 0x40], [0x08, 0x10, 0x20, 0x80]];
        let (Ok(x), Ok(y)) = (usize::try_from(x), usize::try_from(y)) else { return };
        let columns = usize::from(self.columns);
        if x < 2 * columns
            && let Some(cell) = self.cells.get_mut(y / 4 * columns + x / 2)
        {
            *cell = (cell.0 | BITS[x % 2][y % 4], color);
        }
    }

    fn line(&mut self, from: [i64; 2], to: [i64; 2], color: usize) {
        let way = [to[0] - from[0], to[1] - from[1]];
        let steps = way[0].abs().max(way[1].abs()).max(1);
        for step in 0..=steps {
            let part =
                |axis: usize| from[axis] + (2 * way[axis] * step + steps).div_euclid(2 * steps);
            self.set([part(0), part(1)], color);
        }
    }

    fn write(&self, paper: &mut Paper, [left, top]: [u16; 2]) {
        for (row, cells) in (top..).zip(self.cells.chunks(self.columns.into())) {
            let mut column = left;
            // As many of the same colour as there are at once.
            for same in cells.chunk_by(|a, b| (a.0 == 0, a.1) == (b.0 == 0, b.1)) {
                if same[0].0 == 0 {
                    column += u16::try_from(same.len()).unwrap_or(0);
                    continue;
                }
                let text: String = same
                    .iter()
                    .filter_map(|(dots, _)| char::from_u32(0x2800 + u32::from(*dots)))
                    .collect();
                column = paper.text(column, row, Ink::Curve(same[0].1), &text);
            }
        }
    }
}

/// The dot at a share of so many.
fn dot(share: f64, count: i64) -> i64 {
    #[allow(clippy::cast_precision_loss, reason = "a terminal is not that large")]
    let place = share.clamp(-4.0, 5.0) * (count - 1) as f64;
    #[allow(clippy::cast_possible_truncation, reason = "it is within some thousands")]
    let place = (place + 0.5 + ROUNDING).floor() as i64;
    place
}

#[cfg(test)]
mod tests {
    use termite::Size;

    use super::*;
    use crate::testing::{lines, theme};

    fn drawn(lines_: &[([i64; 2], [i64; 2])]) -> Vec<String> {
        let theme = theme();
        let size = Size::new(4, 2);
        let mut paper = Paper::new(size, &theme);
        let mut dots = Dots::new(4, 2);
        for (from, to) in lines_ {
            dots.line(*from, *to, 0);
        }
        dots.write(&mut paper, [0, 0]);
        lines(paper.node(0), size)
    }

    #[test]
    fn a_line_goes_from_dot_to_dot() {
        assert_eq!(drawn(&[([0, 0], [7, 7])]), ["⠑⢄  ", "  ⠑⢄"]);
        assert_eq!(drawn(&[([0, 7], [7, 7])]), ["    ", "⣀⣀⣀⣀"]);
        // What is outside is left out, and a point is a line too.
        assert_eq!(drawn(&[([-90, 0], [90, 0]), ([5, 5], [5, 5])]), ["⠉⠉⠉⠉", "  ⠐ "]);
        assert_eq!(drawn(&[([8, 0], [8, 9]), ([0, 8], [0, 99])]), ["    ", "    "]);
    }

    #[test]
    fn a_place_between_two_dots_is_the_same_everywhere() {
        for noise in [-1e-15, 0.0, 1e-15] {
            assert_eq!(dot(0.5 + noise, 24), 12);
            assert_eq!([dot(noise, 24), dot(1.0 + noise, 24)], [0, 23]);
        }
        assert_eq!(dot(f64::INFINITY, 100), 495);
    }
}
