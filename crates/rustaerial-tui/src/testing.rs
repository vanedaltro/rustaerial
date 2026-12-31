//! Stored screens: what the app shows, as text in `screens/`. After a wanted change, look at
//! what is different when they are stored again:
//!
//! ```sh
//! STORE_SCREENS=1 cargo test -p rustaerial-tui
//! git diff crates/rustaerial-tui/screens
//! ```
//!
//! They must be the same on every machine, so they show no paths and no time of day, only
//! numbers that are rounded, and a simulation that made a certain number of steps.

#[allow(dead_code, reason = "the tests of the program use the rest")]
pub mod pty;

use termite::testing::{Snapshots, UpdateMode};
use termite::{Node, Session, Size};

use crate::theme::{Colours, Look, Theme};

/// A large terminal. The small one is [`SMALLEST`](crate::screen::SMALLEST).
pub const LARGE: Size = Size::new(160, 48);

/// The colours of the stored screens.
pub fn theme() -> Theme {
    Theme::new(Look::Terminal, Colours::Full)
}

fn session(node: Node, size: Size) -> Session {
    let mut session = Session::headless(size, termite::Theme::default()).unwrap();
    theme().apply(&mut session).unwrap();
    session.submit(node).unwrap();
    session
}

/// Compares with the stored screen of this name.
#[track_caller]
pub fn compare(name: &str, node: Node, size: Size) {
    let folder = concat!(env!("CARGO_MANIFEST_DIR"), "/screens");
    let is_storing = std::env::var_os("STORE_SCREENS").is_some();
    let mode = if is_storing { UpdateMode::Always } else { UpdateMode::Never };
    Snapshots::new(folder).update(mode).assert(&mut session(node, size), name);
}

/// The characters alone, one text for each row.
pub fn lines(node: Node, size: Size) -> Vec<String> {
    let frame = session(node, size).draw().unwrap();
    assert_eq!(frame.size(), size);
    let row = |row| {
        (0..size.columns)
            .filter_map(|column| frame.cell(column, row))
            .fold(String::new(), |line, cell| line + cell.symbol())
    };
    (0..size.rows).map(row).collect()
}

/// What `docs/terminal.md` shows are stored screens, so the page cannot become wrong.
#[test]
fn the_page_has_the_stored_screens() {
    let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
    let page = std::fs::read_to_string(format!("{root}/docs/terminal.md")).unwrap();
    for name in ["flight-small", "flight-autopilot", "training-numbers"] {
        let path = format!("{root}/crates/rustaerial-tui/screens/{name}.snap");
        let stored = std::fs::read_to_string(path).unwrap();
        let (_, screen) = stored.split_once("-- text\n").unwrap();
        let (screen, _) = screen.split_once("-- styles").unwrap();
        let screen: Vec<_> = screen.lines().map(|line| line.trim_matches('|').trim_end()).collect();
        assert!(page.contains(&screen.join("\n")), "store {name} in the page again");
    }
}
