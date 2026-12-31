//! What all lists have: a chosen row, and which rows are seen.

use std::ops::Range;

/// Where to go in a list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Move {
    Up,
    Down,
    PageUp,
    PageDown,
    First,
    Last,
}

/// The place in a list. How long the list is, it is told each time.
#[derive(Clone, Copy, Debug, Default)]
pub struct List {
    /// The chosen row.
    pub at: usize,
    /// The first row that is seen.
    first: usize,
    /// How many were seen last.
    page: usize,
}

impl List {
    /// Chooses another row.
    pub fn go(&mut self, to: Move, count: usize) {
        let page = self.page.max(1);
        let to = match to {
            Move::Up => self.at.saturating_sub(1),
            Move::Down => self.at + 1,
            Move::PageUp => self.at.saturating_sub(page),
            Move::PageDown => self.at + page,
            Move::First => 0,
            Move::Last => count,
        };
        self.at = to.min(count.saturating_sub(1));
    }

    /// The rows to show in so much room. The chosen one is among them.
    pub fn seen(&mut self, room: u16, count: usize) -> Range<usize> {
        self.page = room.into();
        self.at = self.at.min(count.saturating_sub(1));
        // No empty rows at the end while there are others before.
        self.first = self.first.min(count.saturating_sub(self.page)).min(self.at);
        self.first = self.first.max((self.at + 1).saturating_sub(self.page));
        self.first..count.min(self.first + self.page)
    }

    /// The row that is seen there, counted from the first that is seen.
    pub fn row_at(&self, row: u16, count: usize) -> Option<usize> {
        let row = usize::from(row);
        Some(self.first + row).filter(|at| row < self.page && *at < count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_chosen_row_is_always_seen() {
        let mut list = List::default();
        assert_eq!(list.seen(3, 10), 0..3);
        for (to, at, seen) in [
            (Move::Down, 1, 0..3),
            (Move::PageDown, 4, 2..5),
            (Move::Up, 3, 2..5),
            (Move::PageUp, 0, 0..3),
            (Move::Up, 0, 0..3),
            (Move::Last, 9, 7..10),
            (Move::Down, 9, 7..10),
        ] {
            list.go(to, 10);
            assert_eq!((list.at, list.seen(3, 10)), (at, seen));
        }
        assert_eq!([list.row_at(1, 10), list.row_at(3, 10)], [Some(8), None]);
        // It became shorter, and the terminal larger.
        assert_eq!((list.seen(5, 4), list.at), (0..4, 3));
        assert_eq!((list.seen(5, 0), list.at), (0..0, 0));
        list.go(Move::Last, 0);
        assert_eq!((list.at, list.row_at(0, 0)), (0, None));
        assert_eq!(list.seen(0, 4), 1..1);
    }
}
