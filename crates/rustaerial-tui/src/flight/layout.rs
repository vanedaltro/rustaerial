//! Where the panels are.
//!
//! ```text
//! 80 by 24                                      large
//! Head                                          Head
//! Status |  Scene    or Parts     or Contacts   Status   |  Scene     | Parts
//!        |                                      Rotors   |            | Values
//! Rotors |  Plots       Values       Sensors    Contacts |  Plots     | Sensors
//! Foot                                          Foot
//! ```
//!
//! In a small terminal a key changes between the pages on the right. In a large one it only
//! says which list has the keys.

use termite::{Rect, Size};

/// A place for a panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Place {
    /// What is open, and how its time goes.
    Head,
    /// How the vehicle moves.
    Status,
    /// The batteries and the speeds of the rotors.
    Rotors,
    /// What the vehicle touches.
    Contacts,
    /// The 3D view.
    Scene,
    /// Curves over time.
    Plots,
    /// The tree of bodies, joints and so on.
    Parts,
    /// The values of the model, to look for and change.
    Values,
    /// Some keys, or what is typed.
    Foot,
    /// What the sensors show.
    Sensors,
    /// What the autopilot does. Only while it flies.
    Autopilot,
}

impl Place {
    /// The key of its node. A panel that needs more than one counts on from there, up to 999.
    pub fn key(self) -> u64 {
        1000 * (self as u64 + 1)
    }
}

/// What a person looks at. The lists have the keys that move in them on their page.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Page {
    #[default]
    View,
    Parts,
    Values,
    /// Only in a small terminal: a large one always shows them.
    Sensors,
}

impl Page {
    const ALL: [Self; 4] = [Self::View, Self::Parts, Self::Values, Self::Sensors];

    /// The next page in a terminal of this size, or the one before.
    pub fn next(self, size: Size, is_back: bool) -> Self {
        let count = if is_large(size) { 3 } else { Self::ALL.len() };
        let by = if is_back { count - 1 } else { 1 };
        Self::ALL[(self as usize % count + by) % count]
    }
}

/// The columns on the left.
const LEFT: u16 = 30;
/// The rows of the autopilot.
const AUTOPILOT: u16 = 3;
/// The columns on the right of a large terminal, and from which size on there are three.
const RIGHT: u16 = 44;
const LARGE: Size = Size::new(130, 34);

fn is_large(size: Size) -> bool {
    size.columns >= LARGE.columns && size.rows >= LARGE.rows
}

/// The panels that are shown, and where.
pub struct Layout {
    pub places: Vec<(Place, Rect)>,
}

impl Layout {
    /// For a terminal of at least [`SMALLEST`](crate::screen::SMALLEST). An autopilot takes its
    /// rows from the rotors, which have some left.
    pub fn new(size: Size, page: Page, has_autopilot: bool) -> Self {
        let Size { columns, rows } = size;
        let height = rows.saturating_sub(2);
        let mut places = vec![
            (Place::Head, Rect::new(0, 0, columns, 1)),
            (Place::Foot, Rect::new(0, i32::from(rows) - 1, columns, 1)),
        ];
        // Some panels below each other, with the rows of all but the last.
        let mut column = |x: u16, width: u16, panels: &[(Place, u16)]| {
            let mut top = 0;
            for (place, rows) in panels {
                let rows = (*rows).min(height - top);
                places.push((*place, Rect::new(x.into(), i32::from(top) + 1, width, rows)));
                top += rows;
            }
        };
        let middle = columns.saturating_sub(LEFT + 1);
        let view = [(Place::Scene, height * 5 / 9), (Place::Plots, height)];
        let list = height * 3 / 8;
        let motion = [(Place::Status, 10), (Place::Autopilot, AUTOPILOT)];
        let (motion, taken) =
            if has_autopilot { (&motion[..], AUTOPILOT) } else { (&motion[..1], 0) };
        if is_large(size) {
            let rest = [(Place::Rotors, height / 2 - 5 - taken), (Place::Contacts, height)];
            column(0, LEFT, &[motion, &rest].concat());
            column(LEFT + 1, middle - RIGHT - 1, &view);
            let right = [(Place::Parts, list), (Place::Values, list), (Place::Sensors, height)];
            column(columns - RIGHT, RIGHT, &right);
        } else {
            column(0, LEFT, &[motion, &[(Place::Rotors, height)]].concat());
            let right = match page {
                Page::View => view,
                Page::Parts | Page::Values => [(Place::Parts, list), (Place::Values, height)],
                Page::Sensors => [(Place::Contacts, height / 2), (Place::Sensors, height)],
            };
            column(LEFT + 1, middle, &right);
        }
        Self { places }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::screen::SMALLEST;

    #[test]
    fn panels_have_room_and_do_not_overlap() {
        let sizes = [SMALLEST, Size::new(129, 90), LARGE, Size::new(500, 200)];
        let cases = sizes.into_iter().flat_map(|size| Page::ALL.map(|page| (size, page)));
        for ((size, page), flies) in cases.flat_map(|case| [(case, false), (case, true)]) {
            let places = Layout::new(size, page, flies).places;
            assert_eq!(places.iter().any(|(place, _)| *place == Place::Autopilot), flies);
            for (index, (place, area)) in places.iter().enumerate() {
                let all = Rect::new(0, 0, size.columns, size.rows);
                assert_eq!(area.intersection(all), *area, "{place:?} in {size:?}");
                let least = match place {
                    Place::Head | Place::Foot => 1,
                    Place::Autopilot => AUTOPILOT,
                    _ => 8,
                };
                assert!(area.height >= least && area.width >= 30, "{place:?} in {size:?}");
                for (other, taken) in &places[..index] {
                    let both = area.intersection(*taken);
                    assert!(both.width == 0 || both.height == 0, "{place:?} and {other:?}");
                }
            }
        }
    }

    #[test]
    fn a_large_terminal_shows_all() {
        assert_eq!(Layout::new(LARGE, Page::View, false).places.len(), 10);
        let small = Layout::new(SMALLEST, Page::View, false).places;
        for place in [Place::Status, Place::Rotors, Place::Scene, Place::Plots] {
            assert!(small.iter().any(|(other, _)| *other == place), "{place:?}");
        }
    }

    #[test]
    fn the_pages_go_round_in_both_directions() {
        for (size, count) in [(SMALLEST, 4), (LARGE, 3)] {
            let mut page = Page::View;
            for _ in 0..count {
                let next = page.next(size, false);
                assert_eq!(next.next(size, true), page);
                page = next;
            }
            assert_eq!(page, Page::View);
        }
        // The terminal grew meanwhile.
        assert_eq!(Page::Sensors.next(LARGE, false), Page::Parts);
    }
}
