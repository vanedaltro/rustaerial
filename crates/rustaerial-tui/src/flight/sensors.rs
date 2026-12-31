//! What the sensors show.

use rustaerial_live::Document;

use super::values::unit;
use crate::paper::{Paper, width};
use crate::text::fit;
use crate::theme::Ink;

pub fn write(document: &mut Document, readings: &[(usize, String)], paper: &mut Paper) {
    paper.title("Sensors", false);
    if readings.is_empty() {
        paper.text(1, 1, Ink::Faint, "There are none.");
    }
    let size = paper.size();
    let rows = usize::from(size.rows.saturating_sub(1));
    // The last row is for how many are left out.
    let count = if readings.len() > rows { rows.saturating_sub(1) } else { readings.len() };
    for (row, (value, name)) in (1..).zip(&readings[..count]) {
        let Some(reading) = document.row(*value) else { continue };
        let end = size.columns.saturating_sub(7);
        let text = fit(&reading.text, end - end / 3);
        paper.text_before(end, row, Ink::Strong, &text);
        paper.text(end + 1, row, Ink::Faint, &fit(unit(reading.info.unit), 6));
        paper.text(1, row, Ink::Text, &fit(name, end.saturating_sub(width(&text) + 2)));
    }
    if count < readings.len() {
        let text = format!("and {} more, see Values", readings.len() - count);
        paper.text(1, size.rows - 1, Ink::Faint, &text);
    }
}
