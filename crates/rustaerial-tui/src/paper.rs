//! Characters to write on: what the panels are made of.

use std::fmt::Display;

use termite::{
    AttributedStyle, CellBuffer, Layer, Node, Rect, RichText, Size, TextOverflow,
    text::{active_profile, str_width},
};

use crate::theme::{Ink, Theme};

/// A rectangle of characters. What does not fit on it is cut off.
pub struct Paper<'t> {
    cells: CellBuffer,
    theme: &'t Theme,
}

impl<'t> Paper<'t> {
    /// An empty one.
    pub fn new(size: Size, theme: &'t Theme) -> Self {
        // Termite refuses only sizes that no terminal has. Nothing can be read then, but it is
        // no reason to end.
        let cells = CellBuffer::new(size).or_else(|| CellBuffer::new(Size::new(1, 1)));
        let mut cells = cells.unwrap_or_else(|| unreachable!("one character always fits"));
        let base = theme.base();
        if base != termite::Style::new() {
            let Size { columns, rows } = cells.size();
            for (column, row) in (0..rows).flat_map(|row| (0..columns).map(move |c| (c, row))) {
                cells.put_glyph(column, row, " ", base.into());
            }
        }
        Self { cells, theme }
    }

    /// Its width and height.
    pub fn size(&self) -> Size {
        self.cells.size()
    }

    /// Writes a text and returns the column behind it. Characters that would do something to a
    /// terminal, for example in the name of a model, become question marks.
    pub fn text(&mut self, column: u16, row: u16, ink: Ink, text: &str) -> u16 {
        self.write(column, row, self.theme.style(ink), text)
    }

    fn write(&mut self, column: u16, row: u16, style: AttributedStyle, text: &str) -> u16 {
        let clean = |sign: char| if sign.is_control() { '?' } else { sign };
        let text: String = text.chars().map(clean).collect();
        let Size { columns, .. } = self.size();
        let room = columns.saturating_sub(column);
        let width = width(&text);
        let text = RichText::plain(text).with_overflow(TextOverflow::Ellipsis);
        let place = Rect::new(column.into(), row.into(), room, 1);
        self.cells.paint_attributed(&text, place, place, style);
        column + width.min(room)
    }

    /// Writes a text that ends before this column.
    pub fn text_before(&mut self, end: u16, row: u16, ink: Ink, text: &str) {
        self.text(end.saturating_sub(width(text)), row, ink, text);
    }

    /// The first row of a panel: its name in a line. A panel that has the keys stands out.
    pub fn title(&mut self, title: &str, has_keys: bool) {
        let ink = if has_keys { Ink::Accent } else { Ink::Faint };
        let columns = self.size().columns;
        self.text(0, 0, ink, &"\u{2500}".repeat(columns.into()));
        let name = if has_keys { Ink::Accent } else { Ink::Strong };
        self.text(2, 0, name, &format!(" {title} "));
    }

    /// Fills a row with keys and what they do.
    pub fn hints(
        &mut self,
        row: u16,
        hints: impl IntoIterator<Item = (impl Display, &'static str)>,
    ) {
        let mut column = 1;
        for (key, word) in hints {
            column = self.text(column, row, Ink::Accent, &key.to_string());
            column = self.text(column + 1, row, Ink::Text, word) + 2;
        }
    }

    /// The finished panel. Every node in a picture needs another key, see
    /// [`Place::key`](crate::flight::layout::Place::key).
    pub fn node(self, key: u64) -> Node {
        Node::cell_buffer(key, self.cells)
    }
}

/// A finished panel in its place. `None` if that is further out than any terminal goes.
pub fn layer(area: Rect, node: Node) -> Option<Layer> {
    let (x, y) = (i16::try_from(area.x).ok()?, i16::try_from(area.y).ok()?);
    Some(Layer { x, y, size: Size::new(area.width, area.height), node })
}

/// How many columns a text needs.
pub fn width(text: &str) -> u16 {
    str_width(text, active_profile()).try_into().unwrap_or(u16::MAX)
}

/// A number with this many digits behind the point. Zero has no sign, so that noise around it
/// does not flicker.
pub fn fixed(number: f64, digits: usize) -> String {
    if !number.is_finite() {
        return "none".into();
    }
    if number.abs() >= 1e9 {
        return format!("{number:.3e}");
    }
    let text = format!("{number:.digits$}");
    let is_zero = text.bytes().all(|sign| matches!(sign, b'-' | b'0' | b'.'));
    text.strip_prefix('-').filter(|_| is_zero).unwrap_or(&text).to_owned()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::theme::{Colours, Look};

    fn written(write: impl FnOnce(&mut Paper)) -> String {
        let theme = Theme::new(Look::Terminal, Colours::None);
        let mut paper = Paper::new(Size::new(12, 1), &theme);
        write(&mut paper);
        paper.cells.cells().iter().map(termite::Cell::symbol).collect()
    }

    #[test]
    fn what_does_not_fit_is_cut_off() {
        assert_eq!(
            written(|paper| assert_eq!(paper.text(2, 0, Ink::Text, "one"), 5)),
            "  one       "
        );
        let long = written(|paper| assert_eq!(paper.text(8, 0, Ink::Text, "seven"), 12));
        assert_eq!(long, "        sev\u{2026}");
        assert_eq!(written(|paper| paper.text_before(12, 0, Ink::Text, "end")), "         end");
        assert_eq!(
            written(|paper| assert_eq!(paper.text(99, 9, Ink::Text, "far"), 99)),
            " ".repeat(12)
        );
        assert_eq!(
            written(|paper| paper.title("Height", true)),
            "\u{2500}\u{2500} Height \u{2500}\u{2500}"
        );
    }

    /// Names come from files that others made.
    #[test]
    fn a_text_cannot_command_the_terminal() {
        let text =
            written(|paper| assert_eq!(paper.text(0, 0, Ink::Text, "a\x1b[2J\r\nb\u{9b}"), 9));
        assert_eq!(text, "a?[2J??b?   ");
    }

    #[test]
    fn numbers_keep_their_width_and_zero_has_no_sign() {
        assert_eq!([fixed(-0.04, 1), fixed(-0.06, 1), fixed(2.0, 0)], ["0.0", "-0.1", "2"]);
        assert_eq!([fixed(f64::NAN, 1), fixed(-1e300, 2)], ["none", "-1.000e300"]);
    }

    #[test]
    fn a_paper_without_room_is_no_mistake() {
        let theme = Theme::new(Look::Dark, Colours::Full);
        let mut paper = Paper::new(Size::new(0, 5), &theme);
        paper.title("Rotors", false);
        assert_eq!(paper.text(0, 0, Ink::Text, "text"), 0);
    }
}
