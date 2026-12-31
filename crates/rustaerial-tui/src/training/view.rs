//! One training: how it goes, or what happens in one of its environments.

use std::sync::Arc;
use std::time::Duration;

use rustaerial_live::plots::rounded_out;
use rustaerial_watch::{End, Point, Seen, State};
use termite::{Layer, Node, Rect, Size};

use super::keys::{Action, VIEW};
use super::remote::Remote;
use super::{Entry, recent, recent_speed};
use crate::chart::Chart;
use crate::drawn::Drawn;
use crate::flight::keys::FLY;
use crate::flight::layout::{Layout, Page, Place};
use crate::flight::{message, plots, rotors, status};
use crate::keys::{Key, find, hints};
use crate::paper::{Paper, layer, width};
use crate::prompt::{Prompt, Typed, Wanted};
use crate::screen::Bell;
use crate::shell::COMMON;
use crate::text::{count, duration, fit, fixed_or_dash, whole, wrap};
use crate::theme::{Ink, Theme};

/// The columns of the numbers.
const LEFT: u16 = 34;
type Read = fn(&Point) -> Option<f64>;

/// The rows of the numbers.
const NUMBERS: u16 = 13;
/// The curves over the whole training, and where they are. The first one has its place beside an
/// environment too.
const CURVES: [(Place, &str, Read); 3] = [
    (Place::Values, "Return of an episode", |point| point.mean_return),
    (Place::Scene, "Actions in an episode", |point| point.mean_length),
    (Place::Plots, "Steps in a second", |point| Some(point.speed())),
];

pub struct View {
    bell: Bell,
    is_env: bool,
    env: usize,
    /// What was asked for last: with which batch, and which environment.
    asked: Option<(u32, usize)>,
    /// The number that is typed.
    prompt: Option<Prompt>,
    remote: Option<Remote>,
    /// What was known when it was drawn last, or when it was seen to be old.
    seen: Seen,
    drawn: Drawn,
    /// Whether something came after it was drawn.
    is_new: bool,
}

impl View {
    pub fn new(bell: Bell) -> Self {
        Self {
            bell,
            is_env: false,
            env: 0,
            asked: None,
            prompt: None,
            remote: None,
            seen: Seen::default(),
            drawn: Drawn::default(),
            is_new: false,
        }
    }

    pub fn update(&mut self, entry: &mut Entry, elapsed: Duration) {
        self.drawn.update(elapsed);
        if self.seen != entry.seen {
            self.seen = entry.seen.clone();
            self.is_new = true;
        }
        let Some(training) = entry.seen.training.clone() else { return };
        self.env = self.env.min(training.envs.saturating_sub(1));
        // States are only sent while somebody looks at them.
        let wanted = (self.is_env && training.envs > 0).then_some((training.batch, self.env));
        if wanted != self.asked {
            entry.watch(wanted.map(|(_, env)| env));
            self.asked = wanted;
        }
        if wanted.is_none() {
            return;
        }
        if !self.remote.as_ref().is_some_and(|remote| remote.is_for(&training)) {
            self.remote = Some(Remote::new(training, self.bell.clone()));
        }
        let state = self.state(entry).cloned();
        if let Some(remote) = &mut self.remote {
            remote.update(state.as_ref(), elapsed);
        }
    }

    /// The state of the environment that is wanted. For a moment after another one was chosen,
    /// there is only that of the last.
    fn state<'a>(&self, entry: &'a Entry) -> Option<&'a Arc<State>> {
        entry.seen.state.as_ref().filter(|state| state.env == self.env)
    }

    /// The environment that is shown, if one is.
    #[cfg(test)]
    pub fn watched(&self) -> Option<usize> {
        self.is_env.then_some(self.env)
    }

    pub fn is_moving(&self) -> bool {
        self.is_env && (self.is_new || self.remote.as_ref().is_some_and(Remote::is_moving))
    }

    pub fn is_typing(&self) -> bool {
        self.prompt.is_some()
    }

    /// Hides the message. Returns whether there was one.
    pub fn hide(&mut self) -> bool {
        self.remote.as_mut().filter(|_| self.is_env).is_some_and(Remote::hide)
    }

    pub fn press(&mut self, key: Key, entry: &Entry) -> bool {
        self.drawn.forget();
        if let Some(mut prompt) = self.prompt.take() {
            match prompt.press(key) {
                Typed::More => self.prompt = Some(prompt),
                Typed::Done => {
                    if let Ok(env) = prompt.text.parse() {
                        self.choose(env, entry);
                    }
                }
                Typed::Left => {}
            }
            return true;
        }
        let Some(action) = find(VIEW, key) else {
            // The keys of the scene do nothing where it is not seen.
            let open = self.remote.as_mut().filter(|_| self.is_env);
            return open.and_then(|remote| remote.open().ok()).is_some_and(|open| {
                if find(FLY, key).is_some() {
                    // It is refused, with the reason.
                    open.document.hover();
                    return true;
                }
                open.scene.press(key, &mut open.document)
            });
        };
        let open = self.remote.as_mut().and_then(|remote| remote.open().ok());
        match action {
            Action::OtherPage => self.is_env = !self.is_env,
            Action::EnvBefore => self.choose(self.env.saturating_sub(1), entry),
            Action::EnvAfter => self.choose(self.env + 1, entry),
            Action::Env => {
                let label = "Number of the environment:".into();
                self.prompt = Some(Prompt::new(Wanted::Environment, label, String::new()));
            }
            Action::Move(to) => {
                if let Some(open) = open {
                    open.plots.go(to, &open.document);
                }
            }
            Action::Span => {
                if let Some(open) = open {
                    open.document.plots.span = plots::next_span(open.document.plots.span);
                }
            }
            Action::Enter | Action::Leave => {}
        }
        true
    }

    pub fn paste(&mut self, text: &str) {
        self.drawn.forget();
        if let Some(prompt) = &mut self.prompt {
            prompt.paste(text);
        }
    }

    /// Whoever chooses an environment wants to see it.
    fn choose(&mut self, env: usize, entry: &Entry) {
        let envs = entry.seen.training.as_ref().map_or(0, |training| training.envs);
        self.env = env.min(envs.saturating_sub(1));
        self.is_env = true;
    }

    /// The panels in a terminal of this size.
    fn places(&self, size: Size) -> Vec<(Place, Rect)> {
        if self.is_env {
            return Layout::new(size, Page::View, false).places;
        }
        let Size { columns, rows } = size;
        let height = rows - 2;
        let mut places = vec![
            (Place::Head, Rect::new(0, 0, columns, 1)),
            (Place::Status, Rect::new(0, 1, LEFT, NUMBERS)),
            (Place::Sensors, Rect::new(0, i32::from(NUMBERS) + 1, LEFT, height - NUMBERS)),
            (Place::Foot, Rect::new(0, i32::from(rows) - 1, columns, 1)),
        ];
        let mut top = 1;
        for (place, left) in CURVES.iter().map(|(place, ..)| *place).zip([3, 2, 1]) {
            let rows = (height + 1 - top) / left;
            let left = LEFT + 1;
            places.push((place, Rect::new(left.into(), top.into(), columns - left, rows)));
            top += rows;
        }
        places
    }

    pub fn layers(&mut self, entry: &Entry, size: Size, theme: &Theme) -> Vec<Layer> {
        if !self.is_env || self.drawn.is_old() {
            self.drawn.forget();
            self.is_new = false;
        }
        let mut layers = Vec::new();
        for (place, area) in self.places(size) {
            let size = Size::new(area.width, area.height);
            let node = self.drawn.get(place, size).unwrap_or_else(|| {
                let node = self.panel(place, size, entry, theme);
                self.drawn.keep(place, size, &node);
                node
            });
            layers.extend(layer(area, node));
        }
        let shown = self.remote.as_ref().filter(|_| self.is_env && self.prompt.is_none());
        if let Some(text) = shown.and_then(Remote::message) {
            let paper = message::write_message(text, Ink::Warning, size, theme);
            let rows = paper.size().rows;
            let area = Rect::new(0, i32::from(size.rows - rows), size.columns, rows);
            layers.extend(layer(area, paper.node(Place::Foot.key() + 1)));
        }
        layers
    }

    fn panel(&mut self, place: Place, size: Size, entry: &Entry, theme: &Theme) -> Node {
        let mut paper = Paper::new(size, theme);
        let state = self.state(entry).cloned();
        match place {
            Place::Head => self.head(entry, &mut paper),
            Place::Foot => self.foot(&mut paper),
            Place::Sensors => write_ends(entry, &mut paper),
            Place::Status if !self.is_env => write_numbers(entry, &mut paper),
            place if !self.is_env || place == CURVES[0].0 => write_curve(entry, place, &mut paper),
            // Only a large terminal has this and the curve.
            Place::Parts => write_env(entry, state.as_deref(), &mut paper),
            _ => match self.remote.as_mut().map(Remote::open) {
                Some(Ok(open)) => match place {
                    Place::Scene => {
                        return open.scene.node(place.key(), &mut open.document, size, theme);
                    }
                    Place::Status => status::write(&mut open.document, &mut paper),
                    Place::Rotors => rotors::write(&mut open.document, &mut paper),
                    Place::Contacts => open.contacts.write(&mut open.document, &mut paper),
                    _ => open.plots.write(&mut open.document, &mut paper),
                },
                waiting => {
                    // It is said where there is most room.
                    if place == Place::Scene {
                        paper.title("View", false);
                        let why = match waiting {
                            Some(Err(why)) => why,
                            _ => "There are no environments yet.",
                        };
                        for (row, line) in (1..).zip(wrap(why, size.columns - 2, 8)) {
                            paper.text(1, row, Ink::Text, &line);
                        }
                    }
                }
            },
        }
        paper.node(place.key())
    }

    fn head(&self, entry: &Entry, paper: &mut Paper) {
        let (status, ink) = entry.status();
        let end = paper.size().columns.saturating_sub(1);
        let state = self.state(entry).filter(|_| self.is_env);
        let right = match (&entry.seen.training, state) {
            // How the episode goes is what the small terminal has no other place for.
            (Some(training), Some(state)) => {
                let time = f64::from(state.actions) * training.action_time;
                let sum: f64 = state.returns.iter().sum();
                format!("env {}  {:.1} s  return {}", self.env, time, fixed_or_dash(Some(sum), 1))
            }
            (Some(_), None) if self.is_env => format!("env {}", self.env),
            (Some(training), None) => format!("task {}", training.task),
            (None, _) => String::new(),
        };
        let room = end.saturating_sub(width(&right).min(end / 2) + width(&status) + 5);
        let column = paper.text(1, 0, Ink::Strong, &fit(&entry.title(), room));
        paper.text(column + 2, 0, ink, &status);
        paper.text_before(end, 0, Ink::Text, &fit(&right, end / 2));
    }

    fn foot(&self, paper: &mut Paper) {
        if let Some(prompt) = &self.prompt {
            prompt.write(paper, 0);
            return;
        }
        let own = hints(VIEW).map(|(key, word)| match (word, self.is_env) {
            ("numbers or environment", true) => (key, "numbers"),
            ("numbers or environment", false) => (key, "one environment"),
            _ => (key, word),
        });
        paper.hints(0, own.chain(hints(COMMON)));
    }
}

/// Rows with a name, a number and its unit.
fn write_rows(paper: &mut Paper, top: u16, rows: &[(&str, String, &str)]) {
    let end = paper.size().columns.saturating_sub(9);
    for (row, (name, number, unit)) in (top..paper.size().rows).zip(rows) {
        paper.text(1, row, Ink::Text, name);
        paper.text_before(end, row, Ink::Strong, number);
        paper.text(end + 1, row, Ink::Faint, unit);
    }
}

fn write_numbers(entry: &Entry, paper: &mut Paper) {
    paper.title("Training", false);
    let seen = &entry.seen;
    let Some(training) = &seen.training else { return };
    let newest = |read: Read| seen.points.iter().rev().find_map(read);
    let speed = recent_speed(&seen.points);
    let length = newest(|point| point.mean_length);
    write_rows(
        paper,
        1,
        &[
            ("Environments", count(training.envs as u64), ""),
            ("Threads", count(training.threads as u64), ""),
            ("Watched for", duration(seen.progress.time), ""),
            ("Steps", count(seen.progress.steps), ""),
            ("Speed", whole(speed), "steps/s"),
            ("Simulated", whole(speed.map(|speed| speed * training.action_time)), "s/s"),
            ("Episodes", count(seen.progress.episodes), ""),
            ("Return", fixed_or_dash(newest(|point| point.mean_return), 2), ""),
            ("Length", fixed_or_dash(length, 0), "actions"),
            ("", fixed_or_dash(length.map(|length| length * training.action_time), 1), "s"),
        ],
    );
    if let Some(End::Impossible(why)) = &seen.end {
        paper.text(1, 12, Ink::Bad, why);
    }
}

/// Why episodes ended, in percent.
fn write_ends(entry: &Entry, paper: &mut Paper) {
    paper.title("Why episodes end", false);
    let Some(training) = &entry.seen.training else { return };
    let points = &entry.seen.points;
    #[allow(clippy::cast_precision_loss, reason = "shares have few digits")]
    let shares = |points: &[Point]| -> Vec<Option<f64>> {
        let sum = |reason: usize| {
            let counts = points.iter().filter_map(|point| point.reasons.get(reason));
            counts.map(|count| *count as f64).sum::<f64>()
        };
        let sums: Vec<f64> = (0..training.reasons.len()).map(sum).collect();
        let all: f64 = sums.iter().sum();
        sums.into_iter().map(|sum| (all > 0.0).then_some(100.0 * sum / all)).collect()
    };
    let recent = shares(recent(points));
    let ends = [paper.size().columns - 9, paper.size().columns - 1];
    for (end, name) in ends.into_iter().zip(["lately", "always"]) {
        paper.text_before(end, 1, Ink::Faint, name);
    }
    let rows = training.reasons.iter().zip(recent.into_iter().zip(shares(points)));
    // The first name is that of an episode which goes on, and others may never happen.
    let rows = rows.filter(|(_, (_, always))| always.is_some_and(|share| share > 0.0));
    for (row, (reason, (recent, always))) in (2..paper.size().rows).zip(rows) {
        paper.text(1, row, Ink::Text, &fit(reason, ends[0] - 9));
        for (end, share) in ends.into_iter().zip([recent, always]) {
            let text = share.map_or("-".into(), |share| format!("{share:.1} %"));
            paper.text_before(end, row, Ink::Strong, &text);
        }
    }
}

fn write_curve(entry: &Entry, place: Place, paper: &mut Paper) {
    let mut curves = CURVES.into_iter().enumerate();
    let Some((color, (_, name, read))) = curves.find(|(_, (other, ..))| *other == place) else {
        return;
    };
    paper.title(name, false);
    let points = entry.seen.points.iter();
    let points = points
        .filter_map(|point| Some([f64::midpoint(point.from, point.to), read(point)?]))
        .collect::<Vec<_>>();
    let (Some(first), Some(last)) = (points.first(), points.last()) else {
        paper.text(1, 1, Ink::Faint, "Nothing yet.");
        return;
    };
    // They become longer in large steps, not with every point. So over a slow connection the
    // curves are sent again only then.
    let times = rounded_out([first[0], last[0].max(first[0] + 1.0)], 5);
    let values = points.iter().fold([f64::INFINITY, f64::NEG_INFINITY], |[least, most], point| {
        [least.min(point[1]), most.max(point[1])]
    });
    let Size { columns, rows } = paper.size();
    if let Some(mut chart) = Chart::new(columns, [1, rows.saturating_sub(2)], times, values) {
        chart.line(&points, color);
        chart.write_curves(paper);
        chart.write_axes(paper);
    }
}

/// The episode of the environment that is watched.
fn write_env(entry: &Entry, state: Option<&State>, paper: &mut Paper) {
    paper.title("Episode", false);
    let (Some(training), Some(state)) = (&entry.seen.training, state) else { return };
    let seconds = |actions: u32| format!("{:.1}", f64::from(actions) * training.action_time);
    let mut rows = vec![
        ("Environment", format!("{} of {}", state.env, training.envs), ""),
        ("Episode", count(state.episode), ""),
        ("Actions", count(state.actions.into()), ""),
        ("", seconds(state.actions), "s"),
    ];
    let agent = |agent: usize| training.agents.get(agent).map_or("", String::as_str);
    let has_one = state.returns.len() < 2;
    let mut add = |name, returns: &[f64]| {
        for (number, sum) in returns.iter().enumerate().take(8) {
            let unit = if has_one { "" } else { agent(number) };
            rows.push((name, fixed_or_dash(Some(*sum), 2), unit));
        }
    };
    add("Return", &state.returns);
    if let Some(last) = &state.last {
        add("Last return", &last.returns);
        rows.push(("Last actions", count(last.actions.into()), ""));
        let reason = training.reasons.get(last.reason).cloned().unwrap_or_default();
        rows.push(("Last end", reason, ""));
    }
    write_rows(paper, 1, &rows);
}
