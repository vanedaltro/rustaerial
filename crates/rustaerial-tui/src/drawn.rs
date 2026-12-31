//! The panels of the last picture. While numbers change by themselves, they stay for a moment.

use std::time::Duration;

use termite::{Node, Size};

use crate::flight::layout::Place;

/// How long numbers stay while they change by themselves. Nobody can read them faster, and over
/// a slow connection most of the text would be digits.
pub const READABLE: Duration = Duration::from_millis(100);

/// The panels as they were drawn last, and how long ago.
#[derive(Default)]
pub struct Drawn {
    panels: Vec<(Place, Size, Node)>,
    age: Duration,
}

impl Drawn {
    pub fn update(&mut self, elapsed: Duration) {
        self.age += elapsed;
    }

    /// Whether they were there long enough to be read.
    pub fn is_old(&self) -> bool {
        self.age >= READABLE
    }

    /// Has everything drawn again, for example after a key.
    pub fn forget(&mut self) {
        *self = Self::default();
    }

    pub fn get(&self, place: Place, size: Size) -> Option<Node> {
        let is_it = |drawn: &&(Place, Size, Node)| (drawn.0, drawn.1) == (place, size);
        self.panels.iter().find(is_it).map(|(_, _, node)| node.clone())
    }

    /// Keeps a panel. The view moves smoothly, so it is not kept.
    pub fn keep(&mut self, place: Place, size: Size, node: &Node) {
        if place != Place::Scene {
            self.panels.push((place, size, node.clone()));
        }
    }
}
