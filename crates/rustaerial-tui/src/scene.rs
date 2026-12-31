//! The 3D view: an image where the terminal can show one, otherwise lines.

pub mod image;
pub mod keys;
pub mod lines;

use std::time::{Duration, Instant};

use rustaerial_live::drawing::Sketch;
use rustaerial_live::{Document, Mark, Marks};
use rustaerial_math::Vec3;
use termite::{Layer, Node, Size};

use crate::keys::{Key, Section, find};
use crate::paper::{Paper, width};
use crate::theme::{Colours, Ink, Theme};
use image::{Abilities, Pictures};
use keys::{Action, KEYS};
use lines::Signs;

/// How far a key turns or moves the scene, as a share of the height of the picture.
const STEP: f64 = 0.04;
/// How much nearer the camera is after a key.
const ZOOM: f64 = 0.8;
/// Lines that move with the camera change nearly every character, so over a connection they are
/// drawn less often than the numbers.
const REMOTE_PERIOD: Duration = Duration::from_millis(100);

/// What the view is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Image,
    Lines(Signs),
}

/// How the 3D view is shown. The camera and what is marked belong to the [`Document`].
#[derive(Debug)]
pub struct Scene {
    abilities: Abilities,
    kind: Kind,
    /// Which characters the lines have, also while there is no image yet.
    signs: Signs,
    /// Why there is no image although somebody wants one.
    problem: Option<String>,
    pictures: Pictures,
    /// Made for the first picture of lines, because a detailed mesh takes a while.
    sketch: Option<Sketch>,
    drawn: Option<Instant>,
    has_begun: bool,
}

impl Default for Scene {
    fn default() -> Self {
        // Stored screens must not depend on the terminal in which somebody runs the tests.
        #[cfg(test)]
        if std::env::var_os(tests::DETECT).is_none() {
            let abilities = Abilities { way: None, is_remote: false, is_set: true };
            return Self::new(abilities, Signs::Braille);
        }
        let is_console = std::env::var("TERM").is_ok_and(|name| name == "linux");
        let signs = if is_console { Signs::Plain } else { Signs::Braille };
        Self::new(Abilities::detect(), signs)
    }
}

impl Scene {
    fn new(abilities: Abilities, signs: Signs) -> Self {
        Self {
            abilities,
            kind: if abilities.is_good() { Kind::Image } else { Kind::Lines(signs) },
            signs,
            problem: None,
            pictures: Pictures::new(abilities.is_remote),
            sketch: None,
            drawn: None,
            has_begun: false,
        }
    }

    /// Takes a key, if it is one of the view.
    pub fn press(&mut self, key: Key, document: &mut Document) -> bool {
        let Some(action) = find(KEYS, key) else { return false };
        self.begin(document);
        let by = |steps: i8| f64::from(steps) * STEP;
        match action {
            Action::Turn(right, down) => document.orbit_mut().turn(by(right), by(down)),
            Action::Pan(right, down) => document.orbit_mut().pan(by(right), by(down)),
            Action::Closer => document.orbit_mut().zoom(ZOOM),
            Action::Farther => document.orbit_mut().zoom(1.0 / ZOOM),
            Action::Follow => follow(document),
            Action::SeeAll => {
                let is_following = document.orbit().follows.is_some();
                document.see_all();
                document.orbit_mut().zoom(ZOOM * ZOOM);
                if is_following {
                    follow(document);
                }
            }
            Action::Marks => next_mark(&mut document.marks),
            Action::Kind => self.next_kind(),
        }
        true
    }

    /// The camera goes with the vehicle from the start, near enough to see it in few characters,
    /// and its trail is there.
    fn begin(&mut self, document: &mut Document) {
        if !std::mem::replace(&mut self.has_begun, true) {
            document.follow(document.vehicle());
            document.orbit_mut().zoom(ZOOM * ZOOM);
            if document.marks == Marks::default() {
                document.marks.toggle(Mark::Trails);
            }
        }
    }

    fn next_kind(&mut self) {
        self.problem = None;
        self.kind = match self.kind {
            Kind::Image => Kind::Lines(Signs::Braille),
            Kind::Lines(Signs::Braille) => Kind::Lines(Signs::Plain),
            Kind::Lines(Signs::Plain) => {
                self.abilities.ask();
                if self.abilities.way.is_some() {
                    Kind::Image
                } else {
                    self.problem = Some("This terminal shows no images".into());
                    Kind::Lines(Signs::Braille)
                }
            }
        };
        if let Kind::Lines(signs) = self.kind {
            self.signs = signs;
        }
    }

    /// The view in this size. It may use the keys of nodes from `key` to `key + 999`.
    pub fn node(&mut self, key: u64, document: &mut Document, size: Size, theme: &Theme) -> Node {
        self.begin(document);
        let mut paper = Paper::new(size, theme);
        paper.title(&title(document), false);
        // One line for the title, and one for words if there are any.
        let words = document.legend().join(", ");
        let has_words = !words.is_empty() || self.problem.is_some();
        let room = Size::new(size.columns, size.rows.saturating_sub(1 + u16::from(has_words)));

        if let Some(image) = self.image(key + 1, document, room, theme) {
            self.write_words(&words, &mut paper);
            let image = Layer { x: 0, y: 1, size: room, node: image };
            return Node::layers(key, paper.node(key + 2), vec![image]);
        }
        let sketch = self.sketch.get_or_insert_with(|| Sketch::new(document.scene()));
        let dots = lines::dots(room);
        // Whoever pauses sees the last state: only a running simulation can wait.
        let can_wait = self.abilities.is_remote && document.is_running() && sketch.size() == dots;
        if !can_wait || self.drawn.is_none_or(|last| last.elapsed() >= REMOTE_PERIOD) {
            sketch.show(document, dots);
            self.drawn = Some(Instant::now());
        }
        lines::write(sketch, self.signs, 1, &mut paper);
        self.write_words(&words, &mut paper);
        paper.node(key)
    }

    fn write_words(&self, words: &str, paper: &mut Paper) {
        let Size { columns, rows } = paper.size();
        let (words, ink) = match &self.problem {
            Some(problem) => (problem.as_str(), Ink::Warning),
            None => (words, Ink::Faint),
        };
        if rows > 1 && !words.is_empty() {
            paper.text(0, rows - 1, Ink::Text, &" ".repeat(columns.into()));
            paper.text(columns.saturating_sub(width(words)) / 2, rows - 1, ink, words);
        }
    }

    /// The image, if there should be one and it is there. After a problem there are lines.
    fn image(
        &mut self,
        key: u64,
        document: &mut Document,
        size: Size,
        theme: &Theme,
    ) -> Option<Node> {
        let way = self.abilities.way.filter(|_| self.kind == Kind::Image);
        // A picture is nothing but colours.
        let Some(way) = way.filter(|_| theme.colours != Colours::None) else {
            self.pictures.clear();
            // The graphics card has nothing to do then, and is not even opened.
            document.set_size([0; 2]);
            return None;
        };
        match self.pictures.node(key, document, way, size) {
            Ok(node) => node,
            Err(problem) => {
                self.pictures.clear();
                document.set_size([0; 2]);
                self.kind = Kind::Lines(self.signs);
                self.problem = Some(format!("No image: {problem}"));
                None
            }
        }
    }

    /// Whether the next picture is another one although the simulation stands still.
    pub fn is_moving(&self) -> bool {
        self.pictures.is_waiting()
    }

    /// Its part of the help, if it has keys.
    pub fn help() -> Option<Section> {
        (!KEYS.is_empty()).then(|| Section::new("View", KEYS))
    }
}

/// Follows the chosen body or the vehicle, or lets it go.
fn follow(document: &mut Document) {
    if document.orbit().follows.is_none()
        && document.chosen().is_none()
        && let Some(vehicle) = document.vehicle()
    {
        document.follow(Some(vehicle));
        document.orbit_mut().target = Vec3::ZERO;
    } else {
        document.follow_chosen();
    }
}

/// Shows the next kind of thing alone, and nothing after the last.
fn next_mark(marks: &mut Marks) {
    // The trail is the first, because it is there from the start.
    let order = || [Mark::Trails].into_iter().chain(Mark::ALL).take(Mark::ALL.len());
    let now = order().position(|mark| marks.has(mark));
    let next = order().nth(now.map_or(0, |now| now + 1));
    *marks = Marks::default();
    if let Some(next) = next {
        marks.toggle(next);
    }
}

/// Says what is on top.
fn title(document: &Document) -> String {
    let marks = document.shown_marks();
    let shown = Mark::ALL.into_iter().filter(|mark| marks.has(*mark));
    let shown: Vec<_> = shown.map(|mark| mark.title().to_lowercase()).collect();
    if shown.is_empty() { "View".into() } else { format!("View with {}", shown.join(", ")) }
}

#[cfg(test)]
mod tests {
    use std::path::Path;
    use std::time::{Duration, Instant};

    use super::*;
    use crate::testing::{compare, lines as text, theme};

    /// Says to a test program that it is in a terminal whose abilities count.
    pub const DETECT: &str = "RUSTAERIAL_TUI_DETECT";

    const SMALL: Size = Size::new(49, 12);
    const LARGE: Size = Size::new(84, 25);

    fn open(path: &str) -> Document {
        let folder = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        Document::open(&folder.join(path), || {}).unwrap()
    }

    /// After so many steps.
    fn after(mut document: Document, steps: u32) -> Document {
        document.steps(steps);
        let started = Instant::now();
        while document.timeline().shown().steps() < steps.into() {
            assert!(started.elapsed() < Duration::from_secs(20), "{:?}", document.problem());
            std::thread::sleep(Duration::from_millis(2));
            document.update(0.002);
        }
        document
    }

    #[test]
    fn pictures_of_lines_are_as_stored() {
        let mut document = after(open("examples/quadrotor.xml"), 100);
        let mut scene = Scene::default();
        let compare = |scene: &mut Scene, document: &mut Document, name: &str, size| {
            compare(name, scene.node(1000, document, size, &theme()), size);
        };
        compare(&mut scene, &mut document, "scene-small", SMALL);
        compare(&mut scene, &mut document, "scene-large", LARGE);
        for key in [Key::Char('i'), Key::Char('i'), Key::Char('l'), Key::Char('v')] {
            assert!(scene.press(key, &mut document));
        }
        compare(&mut scene, &mut document, "scene-plain", SMALL);
        let mut race = open("examples/race.xml");
        compare(&mut Scene::default(), &mut race, "scene-race", LARGE);
    }

    #[test]
    fn keys_move_the_camera_and_show_things() {
        let mut document = open("examples/quadrotor.xml");
        let mut scene = Scene::default();
        scene.begin(&mut document);
        let start = *document.orbit();
        let mut press = |keys: &str| {
            for key in keys.chars() {
                assert!(scene.press(Key::Char(key), &mut document), "{key}");
            }
            (*document.orbit(), document.marks)
        };
        let (closer, _) = press("i");
        assert!(closer.distance < start.distance && closer.follows == Some(1));
        let (back, _) = press("ohljkHLJK");
        assert!((back.distance - start.distance).abs() < 1e-9);
        assert!((back.around - start.around).abs() < 1e-9);
        assert_eq!(press("f").0.follows, None);
        let (again, _) = press("f");
        assert_eq!((again.follows, again.target), (Some(1), Vec3::ZERO));
        assert_eq!(press("ia").0.distance, start.distance);
        // The trail is there from the start, and comes again after all others.
        let has = |marks: Marks, mark| marks.has(mark);
        assert!(has(press("").1, Mark::Trails));
        let (_, forces) = press("m");
        assert!(has(forces, Mark::Forces) && !has(forces, Mark::Trails));
        assert_eq!(press("mmmmmmm").1, Marks::default());
        assert!(has(press("m").1, Mark::Trails));
        assert!(!scene.press(Key::Char('q'), &mut document));
        assert!(!scene.is_moving());
    }

    #[test]
    fn what_lengths_mean_is_below_the_picture() {
        let mut document = open("examples/quadrotor.xml");
        let mut scene = Scene::default();
        scene.press(Key::Char('m'), &mut document);
        let shown = text(scene.node(1, &mut document, SMALL, &theme()), SMALL);
        assert!(shown[0].contains("View with forces"), "{shown:?}");
        assert!(shown[11].contains(" N = "), "{shown:?}");
    }

    /// A broken card, or none, gives lines and says why.
    #[test]
    fn a_problem_with_images_gives_lines() {
        let mut document = open("examples/quadrotor.xml");
        let way = Some(image::Way::Cells);
        let abilities = Abilities { way, is_remote: false, is_set: true };
        let mut scene = Scene::new(abilities, Signs::Braille);
        scene.pictures = Pictures::broken();
        if !rustaerial_live::drawing::can_test() {
            return;
        }
        let started = Instant::now();
        let shown = loop {
            document.update(0.01);
            let shown = text(scene.node(1, &mut document, SMALL, &theme()), SMALL);
            // Until the picture is there, there are lines too.
            assert!(shown[5].chars().any(|sign| ('\u{2801}'..'\u{2900}').contains(&sign)));
            if scene.problem.is_some() {
                break shown;
            }
            assert!(started.elapsed() < Duration::from_secs(20));
            std::thread::sleep(Duration::from_millis(5));
        };
        assert!(shown[11].contains("No image: the terminal takes no picture"), "{shown:?}");
        assert_eq!(scene.kind, Kind::Lines(Signs::Braille));
    }
}
