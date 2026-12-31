//! The autopilot, with keys that need no release, because most terminals do not tell of one.
//! Each press changes a speed by a step, and it stays so.

use rustaerial_live::Document;
use rustaerial_session::Course;

use crate::keys::Binding;
use crate::paper::{Paper, fixed};
use crate::theme::Ink;

use super::keys::{Action, FLY, key_of};

/// One of the speeds of a [`Course`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Way {
    Ahead,
    Left,
    Up,
    Turn,
}

/// What a key changes, in m/s, and how far. The autopilot itself can do a little more.
const STEP: f64 = 0.5;
const MOST: f64 = 3.0;
const MOST_UP: f64 = 2.0;
/// The same for a turn, in degrees per second.
const TURN_STEP: f64 = 30.0;
const MOST_TURN: f64 = 90.0;

/// Begins to hover, or lets go.
pub fn hover_or_not(document: &mut Document) {
    if document.recording_name().is_some() {
        document.complain("Nothing in a recording can be changed.".into());
    } else if document.level().is_some() {
        document.stop_flying();
    } else {
        document.hover();
    }
}

/// Changes a speed by some steps, or all to zero without a way.
pub fn change(document: &mut Document, way: Option<(Way, i8)>) {
    let Some(mut course) = document.course() else {
        document.complain(if document.recording_name().is_some() {
            "Nothing in a recording can be changed.".into()
        } else {
            format!(
                "Nothing flies it. {} makes it hover, then this key works.",
                key_of(Action::Hover)
            )
        });
        return;
    };
    let Some((way, steps)) = way else {
        document.set_course(Course::default());
        return;
    };
    let steps = f64::from(steps);
    let moved = |speed: f64, most: f64| (speed + steps * STEP).clamp(-most, most);
    match way {
        Way::Ahead => course.ahead = moved(course.ahead, MOST),
        Way::Left => course.left = moved(course.left, MOST),
        Way::Up => course.up = moved(course.up, MOST_UP),
        Way::Turn => {
            // Rounded, so that it comes back to zero after as many steps.
            let degrees = course.turn.to_degrees().round() + steps * TURN_STEP;
            course.turn = degrees.clamp(-MOST_TURN, MOST_TURN).to_radians();
        }
    }
    document.set_course(course);
}

/// The paths of all control values.
pub fn controls(document: &Document) -> Vec<String> {
    let parts = document.parts().iter();
    let actuators = parts.filter(|part| part.kind == rustaerial_session::PartKind::Actuator);
    actuators.map(|part| format!("{}/control", part.path)).collect()
}

/// Whether a vehicle that could fly does not, because nothing tells its motors to turn. People
/// should hear of it, or they only see it fall.
pub fn has_motors_off(document: &mut Document, controls: &[String]) -> bool {
    document.can_hover()
        && document.level().is_none()
        && document.recording_name().is_none()
        && document.failure().is_none()
        && document.timeline().is_live()
        && controls.iter().all(|path| document.number(path) == Some(0.0))
}

/// What it was told, in the words of its keys.
pub fn write(document: &Document, paper: &mut Paper) {
    let Some(course) = document.course() else { return };
    let autopilot = document.flying().and_then(|flying| flying.autopilot);
    let title = if autopilot.is_some_and(|autopilot| autopilot.is_taking_off) {
        "Autopilot takes off"
    } else if course == Course::default() {
        "Autopilot hovers"
    } else {
        "Autopilot flies"
    };
    paper.title(title, true);
    let word = |speed: f64, plus, minus| if speed < 0.0 { minus } else { plus };
    let mut row = |row, words: [(&str, f64, usize, &str); 2]| {
        let mut column = 1;
        for (name, number, digits, unit) in words {
            column = paper.text(column, row, Ink::Text, name) + 1;
            column = paper.text(column, row, Ink::Strong, &fixed(number.abs(), digits)) + 1;
            // The second words stand below each other.
            column = (paper.text(column, row, Ink::Faint, unit) + 1).max(15);
        }
    };
    let Course { ahead, left, up, turn } = course;
    row(
        1,
        [
            (word(ahead, "ahead", "back"), ahead, 1, "m/s"),
            (word(left, "left", "right"), left, 1, "m/s"),
        ],
    );
    row(
        2,
        [
            (word(up, "up", "down"), up, 1, "m/s"),
            (word(turn, "turn L", "turn R"), turn.to_degrees(), 0, "deg/s"),
        ],
    );
}

/// The keys of the last line while it flies. There is no room for a word for each.
pub fn hints() -> [(String, &'static str); 4] {
    let keys = |wanted: &[(Way, i8)]| {
        let is_wanted = |binding: &&Binding<Action>| matches!(binding.action, Action::Course(way) if wanted.contains(&way));
        let keys = FLY.iter().filter(is_wanted).filter_map(|binding| binding.keys.first());
        keys.map(ToString::to_string).collect::<Vec<_>>().join(" ")
    };
    [
        (key_of(Action::Hover), "let go"),
        (keys(&[(Way::Ahead, 1), (Way::Ahead, -1), (Way::Left, 1), (Way::Left, -1)]), "move"),
        (keys(&[(Way::Up, 1), (Way::Up, -1)]), "height"),
        (keys(&[(Way::Turn, 1), (Way::Turn, -1)]), "turn"),
    ]
}
