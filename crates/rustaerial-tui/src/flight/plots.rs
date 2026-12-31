//! Curves over time, made of dots. Each character has two by four of them.

use rustaerial_live::Document;
use rustaerial_live::document::number_text;
use rustaerial_live::plots::{Plot, SPANS, rounded_out};

use super::status::shown_body;
use super::values::unit;
use crate::chart::Chart;
use crate::list::Move;
use crate::paper::{Paper, width};
use crate::text::fit_end;
use crate::theme::Ink;

/// So many rows a plot needs to be of use.
const LEAST: u16 = 9;
/// The width of a curve's entry in the list of names.
const ENTRY: u16 = 24;
/// A little more than what rounding does.
const ROUNDING: f64 = 1e-6;

/// Which plots are seen, if not all of them have room.
#[derive(Debug, Default)]
pub struct Plots {
    first: usize,
    /// The columns of the curves, and the times there, for clicks.
    place: Option<(u16, u16, [f64; 2])>,
}

impl Plots {
    /// Begins with the height, so that there is something to see.
    pub fn new(document: &mut Document) -> Self {
        if let Some(part) = shown_body(document).and_then(|body| document.parts().get(body)) {
            let path = format!("{}/position", part.path);
            if let Some(info) = document.find(&path).and_then(|value| document.info(value)) {
                let unit = info.unit;
                document.plots.add_path(unit, format!("{path}/z"));
            }
        }
        Self::default()
    }

    pub fn go(&mut self, to: Move, document: &Document) {
        let last = document.plots.list.len().saturating_sub(1);
        self.first = match to {
            Move::Up | Move::PageUp => self.first.saturating_sub(1),
            Move::Down | Move::PageDown => self.first + 1,
            Move::First => 0,
            Move::Last => last,
        }
        .min(last);
    }

    /// Shows the last plot, because something was added to it, or the one that has it.
    pub fn show(&mut self, path: &str, document: &Document) {
        let has = |plot: &Plot| plot.curves.iter().any(|curve| curve.path.starts_with(path));
        self.first = document.plots.list.iter().position(has).unwrap_or(self.first);
    }

    /// The time in this column.
    pub fn time_at(&self, column: u16) -> Option<f64> {
        let (start, columns, times) = self.place?;
        let across = f64::from(column.checked_sub(start)?) / f64::from(columns.max(2) - 1);
        (across <= 1.0).then(|| times[0] + (times[1] - times[0]) * across)
    }

    pub fn write(&mut self, document: &mut Document, paper: &mut Paper) {
        self.place = None;
        let size = paper.size();
        let count = document.plots.list.len();
        let span = document.plots.span.map_or("whole run".into(), |span| format!("last {span} s"));
        if count == 0 {
            paper.title("Plots", false);
            paper.text(1, 1, Ink::Faint, "Choose a value in the list and press p.");
            return;
        }
        let room = size.rows.saturating_sub(1);
        let most = usize::from((room / LEAST).max(1)).min(count);
        self.first = self.first.min(count - most);
        let seen = self.first..self.first + most;
        let title = if most == count {
            format!("Plots, {span}")
        } else {
            format!("Plot {} of {count}, {span}", seen.start + 1)
        };
        paper.title(&title, false);
        let times = times(document);
        let mut top = 1;
        for (left, number) in (1..=u16::try_from(most).unwrap_or(1)).rev().zip(seen) {
            let rows = (size.rows - top) / left;
            self.plot(document, paper, number, times, [top, rows]);
            top += rows;
        }
    }

    fn plot(
        &mut self,
        document: &mut Document,
        paper: &mut Paper,
        number: usize,
        times: [f64; 2],
        [top, rows]: [u16; 2],
    ) {
        let columns = paper.size().columns;
        let names = &document.plots.list[number];
        let unit = unit(names.unit);
        let names: Vec<(String, usize)> =
            names.curves.iter().map(|curve| (curve.path.clone(), curve.color)).collect();
        // The names of the curves, with what they are at the moment that is shown.
        let across = (columns / ENTRY).clamp(1, u16::try_from(names.len()).unwrap_or(1).max(1));
        let entry = columns / across;
        let most = rows.saturating_sub(4).max(1);
        let mut place = [0, 0];
        for (path, color) in &names {
            let value = document.number(path).map_or("none".into(), number_text);
            let text = if across == 1 { format!("{value} {unit}") } else { value };
            let start = paper.text(place[0] * entry, top + place[1], Ink::Curve(*color), " ");
            let start = paper.text(start, top + place[1], Ink::Curve(*color), &mark(*color));
            let room = entry.saturating_sub(width(&text) + 5);
            let start = paper.text(start + 1, top + place[1], Ink::Text, &fit_end(path, room)) + 1;
            paper.text(start, top + place[1], Ink::Strong, &text);
            place[0] += 1;
            if place[0] == across {
                place = [0, place[1] + 1];
            }
            if place[1] == most {
                break;
            }
        }
        let used = (place[1] + u16::from(place[0] > 0)).min(most);
        let area = [top + used, rows.saturating_sub(used + 1)];
        if area[1] > 0 {
            self.curves(document, paper, number, times, area);
        }
    }

    fn curves(
        &mut self,
        document: &Document,
        paper: &mut Paper,
        number: usize,
        times: [f64; 2],
        [top, rows]: [u16; 2],
    ) {
        let plot = &document.plots.list[number];
        let columns = paper.size().columns;
        let Some(mut chart) = Chart::new(columns, [top, rows], times, plot.values(times)) else {
            return;
        };
        self.place = Some((chart.left, chart.columns, times));

        let mut ends = Vec::new();
        for curve in &plot.curves {
            let line = curve.line(times, usize::from(chart.columns) * 2);
            for piece in &line {
                chart.line(piece, curve.color);
            }
            let mut points = line.iter().flatten().rev();
            if let Some([time, value]) = points.find(|[time, _]| *time <= times[1]) {
                ends.push((chart.column(*time), chart.row(*value), curve.color));
            }
        }
        chart.write_axes(paper);
        if !document.timeline().is_live() {
            // The moment that is shown, behind the curves.
            let at = chart.column(document.timeline().shown().time());
            for row in top..top + rows {
                paper.text(at, row, Ink::Accent, "\u{2502}");
            }
        }
        chart.write_curves(paper);
        // Without colours, or with too few for all, the numbers tell which curve is which.
        let mut taken = vec![false; rows.into()];
        for (column, row, color) in ends {
            let row = usize::from(row - top);
            let near = |distance: usize| [row.checked_sub(distance), Some(row + distance)];
            let mut free = (0..taken.len()).flat_map(near).flatten();
            if let Some(row) = free.find(|row| taken.get(*row) == Some(&false)) {
                taken[row] = true;
                let row = top + u16::try_from(row).unwrap_or(0);
                let column = (column + 2).min(chart.left + chart.columns);
                paper.text(column, row, Ink::Curve(color), &mark(color));
            }
        }
    }
}

/// The number of a curve in its plot.
fn mark(color: usize) -> String {
    (color + 1).to_string()
}

/// The times of all plots. They move on in larger steps, not with every moment, so that over
/// a slow connection the curves are sent again only then.
fn times(document: &Document) -> [f64; 2] {
    let [first, last] = document.plots.times(document.timeline());
    let Some(span) = document.plots.span else { return rounded_out([first, last], 5) };
    let start = document.timeline().start();
    let step = span / 10.0;
    let first = start + ((first - start) / step - ROUNDING).ceil() * step;
    [first, first + span]
}

/// The next choice of how much time the plots show.
pub fn next_span(span: Option<f64>) -> Option<f64> {
    let at = SPANS.iter().position(|other| *other == span).unwrap_or(0);
    SPANS[(at + 1) % SPANS.len()]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spans_go_round() {
        let mut span = Some(10.0);
        for _ in SPANS {
            span = next_span(span);
        }
        assert_eq!(span, Some(10.0));
    }
}
