//! The screen for a model that is simulated, or for a recording.
//!
//! [`layout`] says where each panel is. A panel is a function that writes on a [`Paper`] what
//! the [`Document`] says, and [`Flight`] puts them together and gives the keys to whoever they
//! are for.

pub mod contacts;
mod fly;
pub mod keys;
pub mod layout;
pub mod message;
pub mod parts;
pub mod plots;
pub mod rotors;
mod sensors;
pub mod status;
pub mod values;

use std::time::Duration;

use rustaerial_live::Document;
use rustaerial_live::simulation::SPEEDS;
use rustaerial_session::{Change, Data, PartKind};
use termite::{Node, PointerButton, PointerKind, Rect, Size};

use crate::TuiError;
use crate::drawn::Drawn;
use crate::keys::{Key, Section, find};
use crate::list::Move;
use crate::paper::{Paper, layer};
use crate::prompt::{Prompt, TYPING, Typed, Wanted};
use crate::scene::Scene;
use crate::screen::{SMALLEST, Screen};
use crate::theme::Theme;
use contacts::Contacts;
use keys::{Action, TABLES};
use layout::{Layout, Page, Place};
use parts::Tree;
use plots::Plots;
use values::Values;

/// The share of the time in the plots by which an arrow goes back or forward.
const STRIDE: f64 = 0.02;

/// An open model or recording with what is shown of it.
pub struct Flight {
    document: Document,
    scene: Scene,
    page: Page,
    tree: Tree,
    values: Values,
    plots: Plots,
    contacts: Contacts,
    /// The value of each sensor, and its name.
    readings: Vec<(usize, String)>,
    /// The paths of all control values.
    controls: Vec<String>,
    are_motors_off: bool,
    /// What is typed now.
    prompt: Option<Prompt>,
    /// Why the simulation failed. The message can be hidden before the end.
    failure: Option<String>,
    size: Size,
    /// Where the panels were in the last picture.
    places: Vec<(Place, Rect)>,
    drawn: Drawn,
}

impl Flight {
    pub fn new(mut document: Document) -> Self {
        let plots = Plots::new(&mut document);
        let sensors = document.parts().iter().filter(|part| part.kind == PartKind::Sensor);
        let reading = |path: &str| document.find(&format!("{path}/value"));
        let readings =
            sensors.filter_map(|part| Some((reading(&part.path)?, part.name.clone()))).collect();
        Self {
            tree: Tree::new(document.parts()),
            controls: fly::controls(&document),
            are_motors_off: false,
            document,
            scene: Scene::default(),
            page: Page::default(),
            values: Values::default(),
            plots,
            contacts: Contacts::default(),
            readings,
            prompt: None,
            failure: None,
            size: SMALLEST,
            places: Vec::new(),
            drawn: Drawn::default(),
        }
    }

    fn act(&mut self, action: Action) {
        let document = &mut self.document;
        match action {
            Action::Run => document.run_or_pause(),
            Action::Step(count) => document.steps(count),
            Action::Back(count) => {
                document.timeline_mut().go(-isize::try_from(count).unwrap_or(isize::MAX));
            }
            Action::Reset => document.reset(),
            Action::Slower => {
                let slower = SPEEDS.into_iter().rev().find(|speed| *speed < document.speed());
                document.set_speed(slower.unwrap_or(SPEEDS[0]));
            }
            Action::Faster => {
                let faster = SPEEDS.into_iter().find(|speed| *speed > document.speed());
                document.set_speed(faster.unwrap_or(SPEEDS[SPEEDS.len() - 1]));
            }
            Action::Wind => {
                if let Some(value) = document.find("air/wind") {
                    self.ask_for(value, "Wind along x, y, z in m/s:".into());
                }
            }
            Action::Set => {
                if document.recording_name().is_some() {
                    document.complain("Nothing in a recording can be changed.".into());
                } else {
                    let label = "Set path=value:".into();
                    self.prompt = Some(Prompt::new(Wanted::Set, label, String::new()));
                }
            }
            Action::Hover => fly::hover_or_not(document),
            Action::Course(way) => fly::change(document, Some(way)),
            Action::Stop => fly::change(document, None),
            Action::Earlier => self.look(-STRIDE),
            Action::Later => self.look(STRIDE),
            Action::Start => document.timeline_mut().look_at_share(0.0),
            Action::Now => document.timeline_mut().go_live(),
            Action::NextPage => self.page = self.page.next(self.size, false),
            Action::LastPage => self.page = self.page.next(self.size, true),
            Action::Search => self.search(),
            Action::Move(to) => match self.page {
                Page::Parts => self.tree.go(to, document),
                Page::Values => self.values.go(to, document),
                Page::View | Page::Sensors => self.plots.go(to, document),
            },
            Action::Enter => match self.page {
                Page::Parts => self.tree.open_or_close(document.parts()),
                Page::Values => {
                    if let Some(value) = self.values.chosen(document) {
                        self.ask_for(value, "New value:".into());
                    }
                }
                Page::View | Page::Sensors => {}
            },
            Action::Plot => self.plot(),
            Action::Span => document.plots.span = plots::next_span(document.plots.span),
            Action::Leave => self.leave(),
        }
    }

    /// Goes back or forward by a share of what the plots show.
    fn look(&mut self, share: f64) {
        let [first, last] = self.document.plots.times(self.document.timeline());
        let timeline = self.document.timeline_mut();
        let at = timeline.earlier().unwrap_or(timeline.end());
        timeline.look_at(at + share * (last - first));
    }

    /// Lets a person type what a value becomes, if it can be changed.
    fn ask_for(&mut self, value: usize, label: String) {
        let is_recorded = self.document.recording_name().is_some();
        let Some(row) = self.document.row(value) else { return };
        if let Some(refusal) = values::refusal(&row, is_recorded) {
            self.document.complain(refusal);
            return;
        }
        let text = self.document.exact_text(value).unwrap_or_default();
        self.prompt = Some(Prompt::new(Wanted::Change(row.info.path), label, text));
    }

    /// Begins to search where one is. In the other panels, it goes to the values.
    fn search(&mut self) {
        let (wanted, label, words) = if self.page == Page::Parts {
            (Wanted::Part, "Search parts:", self.tree.words())
        } else {
            self.page = Page::Values;
            (Wanted::Value, "Search values:", self.values.words())
        };
        self.prompt = Some(Prompt::new(wanted, label.into(), words.into()));
    }

    fn plot(&mut self) {
        let document = &mut self.document;
        let chosen = (self.page == Page::Values).then(|| self.values.chosen(document)).flatten();
        let Some(value) = chosen else {
            document.complain("Choose a value first. Tab goes to the list of them.".into());
            return;
        };
        let path = document.info(value).map_or(String::new(), |info| info.path.clone());
        if document.has_curve(value) {
            document.plot_or_not(value);
            self.plots.show(&path, document);
        } else {
            document.complain(format!("{path} is no number now, so it has no curve."));
        }
    }

    /// One thing after the other: a message, then the search, then the chosen part.
    fn leave(&mut self) {
        let document = &mut self.document;
        if document.problem().is_some() || document.done().is_some() {
            document.dismiss();
        } else if !document.warnings().is_empty() {
            document.forget_warnings();
        } else if self.page == Page::Parts && !self.tree.words().is_empty() {
            self.tree.search("", document.parts());
        } else if self.page != Page::Parts && !self.values.words().is_empty() {
            self.values.search("");
        } else {
            document.choose(None);
        }
    }

    /// A key while something is typed.
    fn type_key(&mut self, mut prompt: Prompt, key: Key) {
        let typed = prompt.press(key);
        let text = if typed == Typed::Left { "" } else { &prompt.text };
        // A search shows at once what it finds.
        match &prompt.wanted {
            Wanted::Part => self.tree.search(text, self.document.parts()),
            Wanted::Value => self.values.search(text),
            Wanted::Change(path) if typed == Typed::Done => {
                let (path, to) = (path.clone(), Data::from_text(text));
                self.document.set(Change { path, to, copy: None });
            }
            Wanted::Set if typed == Typed::Done && !text.trim().is_empty() => {
                match Change::from_text(text) {
                    Ok(change) => self.document.set(change),
                    Err(error) => self.document.complain(error.to_string()),
                }
            }
            _ => {}
        }
        match (typed, &prompt.wanted) {
            (Typed::More, _) => self.prompt = Some(prompt),
            // What was found can be chosen at once.
            (Typed::Done, Wanted::Part) => self.tree.choose(&mut self.document),
            _ => {}
        }
    }

    fn panel(&mut self, place: Place, size: Size, theme: &Theme) -> Node {
        if place == Place::Scene {
            return self.scene.node(place.key(), &mut self.document, size, theme);
        }
        let mut paper = Paper::new(size, theme);
        let document = &mut self.document;
        let is_flying = document.course().is_some();
        match place {
            Place::Head => message::head(document, self.are_motors_off, &mut paper),
            Place::Autopilot => fly::write(document, &mut paper),
            Place::Status => status::write(document, &mut paper),
            Place::Rotors => rotors::write(document, &mut paper),
            Place::Plots => self.plots.write(document, &mut paper),
            Place::Parts => self.tree.write(document, &mut paper, self.page == Page::Parts),
            Place::Values => self.values.write(document, &mut paper, self.page == Page::Values),
            Place::Contacts => self.contacts.write(document, &mut paper),
            Place::Sensors => sensors::write(document, &self.readings, &mut paper),
            Place::Foot => match &self.prompt {
                Some(prompt) => prompt.write(&mut paper, 0),
                None => message::foot(self.page, is_flying, self.are_motors_off, &mut paper),
            },
            Place::Scene => {}
        }
        paper.node(place.key())
    }
}

impl Screen for Flight {
    fn update(&mut self, elapsed: Duration) {
        self.drawn.update(elapsed);
        self.document.update(elapsed.as_secs_f64());
        self.tree.follow(&self.document);
        match self.document.failure() {
            None => self.failure = None,
            Some(failure) if self.document.problem().is_some() || self.failure.is_none() => {
                self.failure = Some(failure.to_owned());
            }
            Some(_) => {}
        }
    }

    fn is_moving(&self) -> bool {
        self.document.is_running() || self.document.is_reading() || self.scene.is_moving()
    }

    fn press(&mut self, key: Key) -> bool {
        // What a key does is seen at once.
        self.drawn.forget();
        if let Some(prompt) = self.prompt.take() {
            self.type_key(prompt, key);
            return true;
        }
        let action = TABLES.iter().find_map(|(_, table)| find(table, key));
        // What was done is read by then. Other messages stay until somebody hides them.
        if self.document.problem().is_none()
            && self.document.done().is_some()
            && action != Some(Action::Leave)
        {
            self.document.dismiss();
        }
        let Some(action) = action else { return self.scene.press(key, &mut self.document) };
        self.act(action);
        true
    }

    fn paste(&mut self, text: &str) {
        self.drawn.forget();
        if let Some(prompt) = &mut self.prompt {
            prompt.paste(text);
            match prompt.wanted {
                Wanted::Part => self.tree.search(&prompt.text, self.document.parts()),
                Wanted::Value => self.values.search(&prompt.text),
                _ => {}
            }
        }
    }

    fn point(&mut self, [column, row]: [u16; 2], pointer: PointerKind) {
        let at = |area: &Rect| {
            let (x, y) = (i32::from(column) - area.x, i32::from(row) - area.y);
            let (x, y) = (u16::try_from(x).ok()?, u16::try_from(y).ok()?);
            (x < area.width && y < area.height).then_some([x, y])
        };
        let find = |(place, area): &(Place, Rect)| Some((*place, at(area)?));
        self.drawn.forget();
        let Some((place, [x, y])) = self.places.iter().find_map(find) else { return };
        if self.prompt.is_some() {
            return;
        }
        let document = &mut self.document;
        match (pointer, place) {
            (PointerKind::Wheel { y: turned, .. }, _) if turned != 0 => {
                let to = if turned < 0 { Move::Up } else { Move::Down };
                match place {
                    Place::Parts => self.tree.go(to, document),
                    Place::Values => self.values.go(to, document),
                    Place::Plots => self.plots.go(to, document),
                    _ => {}
                }
            }
            (PointerKind::Down(PointerButton::Left), Place::Head) => document.run_or_pause(),
            (PointerKind::Down(PointerButton::Left), Place::Parts) => {
                self.page = Page::Parts;
                self.tree.click(y, document);
            }
            (PointerKind::Down(PointerButton::Left), Place::Values) => {
                let had_keys = self.page == Page::Values;
                self.page = Page::Values;
                if self.values.click(y, document) && had_keys {
                    self.act(Action::Enter);
                }
            }
            (
                PointerKind::Down(PointerButton::Left) | PointerKind::Drag(PointerButton::Left),
                Place::Plots,
            ) => {
                if let Some(time) = self.plots.time_at(x) {
                    document.timeline_mut().look_at(time);
                }
            }
            _ => {}
        }
    }

    fn node(&mut self, size: Size, theme: &Theme) -> Node {
        self.size = size;
        self.places = Layout::new(size, self.page, self.document.course().is_some()).places;
        self.are_motors_off = fly::has_motors_off(&mut self.document, &self.controls);
        if !self.document.is_running() || self.drawn.is_old() {
            self.drawn.forget();
        }
        let mut layers = Vec::new();
        for (place, area) in self.places.clone() {
            let size = Size::new(area.width, area.height);
            let node = self.drawn.get(place, size).unwrap_or_else(|| {
                let node = self.panel(place, size, theme);
                self.drawn.keep(place, size, &node);
                node
            });
            layers.extend(layer(area, node));
        }
        // While somebody types, the message waits.
        if self.prompt.is_none()
            && let Some(message) = message::message(&self.document, size, theme)
        {
            let rows = message.size().rows;
            let area = Rect::new(0, i32::from(size.rows) - i32::from(rows), size.columns, rows);
            layers.extend(layer(area, message.node(Place::Foot.key() + 1)));
        }
        // The keys of the places begin after it.
        Node::layers(0, Paper::new(size, theme).node(1), layers)
    }

    fn help(&self) -> Vec<Section> {
        let mut help: Vec<Section> =
            TABLES.iter().map(|(title, table)| Section::new(title, table)).collect();
        help.extend(Scene::help());
        help.push(Section::new("While you type", TYPING));
        help.push(Section::of_mouse(&[
            ("Click", "Choose a part or a value; again, open or change it"),
            ("Click, drag", "In a plot, look at that moment"),
            ("Click", "On the first line, run or pause"),
            ("Wheel", "Move in a list"),
        ]));
        help
    }

    fn close(self: Box<Self>) -> Result<(), TuiError> {
        let failure = self.failure;
        if let Some(problem) = self.document.close() {
            return Err(TuiError::Unfinished(problem));
        }
        failure.map_or(Ok(()), |failure| Err(TuiError::Simulation(failure)))
    }
}

#[cfg(test)]
mod tests;
