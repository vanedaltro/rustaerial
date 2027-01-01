//! What a training and its watchers say to each other. The page of the crate explains it.

use std::collections::BTreeMap;
use std::path::PathBuf;

use rustaerial_model::Quantity;
use serde::{Deserialize, Serialize, Serializer};

/// The version of the format.
pub const VERSION: u32 = 1;
/// The most bytes of a line that a training sends.
pub const LONGEST_MESSAGE: usize = 4 << 20;
/// The most bytes of a line that a watcher sends.
pub const LONGEST_REQUEST: usize = 1000;
/// The most points of a training at once.
pub const MOST_POINTS: usize = 600;

/// What a training says.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Message {
    /// What runs.
    Training(Training),
    /// How it went.
    Points(Points),
    /// How far it is.
    Progress(Progress),
    /// The environment that the watcher asked for.
    State(State),
    /// Why a request cannot be answered.
    Problem(String),
    /// It ended in order.
    End {},
}

/// What a watcher says.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum Request {
    /// The environment whose state it wants to see, or none.
    Watch(Option<usize>),
}

/// What runs.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Training {
    /// The version of the format.
    pub version: u32,
    /// What the user calls it.
    pub title: String,
    /// The number of its process.
    pub process: u32,
    /// Counts the batches of environments that it had, from 1. It can go on with others, for
    /// example for a harder task. With 0 it has none yet, and all that follows is empty.
    pub batch: u32,
    /// The name of the task.
    pub task: String,
    /// The file of the model, if it has one.
    pub model: Option<PathBuf>,
    /// When that was changed last, in seconds since 1970, as the training found it.
    pub model_changed: Option<u64>,
    /// How many environments there are.
    pub envs: usize,
    /// The names of the agents in each.
    pub agents: Vec<String>,
    /// How many threads step them.
    pub threads: usize,
    /// How many seconds an action lasts.
    pub action_time: f64,
    /// How many seconds a step of the engine lasts.
    pub timestep: f64,
    /// What contacts do: `off`, `detect` or `solve`. The task may differ from the model.
    pub contact: String,
    /// Whether the sensors of the model work.
    pub sensors: bool,
    /// Why episodes can be over, in the order of [`Point::reasons`]. When other environments
    /// follow, new ones come at the end.
    pub reasons: Vec<String>,
}

/// Points of the curves.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Points {
    /// The place of the first of them. They replace all that were there from this place on.
    /// When there are too many, two become one, and all come again from 0.
    pub first: usize,
    /// The points.
    pub list: Vec<Point>,
}

/// What happened in a part of the training, which lasts a second or more.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Point {
    /// When it began, in seconds since the training opened its socket.
    pub from: f64,
    /// When it was over.
    pub to: f64,
    /// How many steps were made, of all environments together.
    pub steps: u64,
    /// How many episodes were over.
    pub episodes: u64,
    /// The mean sum of the rewards of an agent in these episodes. None if there were no
    /// episodes, or if it is not finite.
    pub mean_return: Option<f64>,
    /// The mean number of actions of these episodes.
    pub mean_length: Option<f64>,
    /// How many of them were over for each of [`Training::reasons`].
    pub reasons: Vec<u64>,
}

impl Point {
    /// Steps in a second.
    #[must_use]
    #[allow(clippy::cast_precision_loss, reason = "nobody needs so many digits")]
    pub fn speed(&self) -> f64 {
        let time = self.to - self.from;
        if time > 0.0 { self.steps as f64 / time } else { 0.0 }
    }
}

/// How far a training is.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Progress {
    /// Seconds since it opened its socket.
    pub time: f64,
    /// How many steps were made since, of all environments together.
    pub steps: u64,
    /// How many episodes were over since.
    pub episodes: u64,
    /// How many seconds ago the last step was. Many trainings make no steps while they learn.
    pub idle: f64,
}

/// One environment at one moment.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct State {
    /// Its number.
    pub env: usize,
    /// The number of its episode.
    pub episode: u64,
    /// How many actions this episode has had.
    pub actions: u32,
    /// How many steps of the engine that is.
    pub steps: u64,
    /// The sum of the rewards of each agent in this episode.
    pub returns: Vec<f64>,
    /// The last episode of this environment that was over, if one was.
    pub last: Option<Episode>,
    /// The numbers of the state of the engine. Their names are those of [`Quantity`] with small
    /// letters: `positions`, `rotors` and so on. What is only for the engine is missing.
    #[serde(serialize_with = "short")]
    pub numbers: BTreeMap<String, Vec<f64>>,
}

/// An episode that is over.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Episode {
    /// The sum of the rewards of each agent.
    pub returns: Vec<f64>,
    /// How many actions it had.
    pub actions: u32,
    /// Why it was over, a place in [`Training::reasons`].
    pub reason: usize,
}

/// The quantities that are sent. The others are what the solver and the sensors remember.
pub(crate) const QUANTITIES: [(Quantity, &str); 17] = [
    (Quantity::Positions, "positions"),
    (Quantity::Velocities, "velocities"),
    (Quantity::Activations, "activations"),
    (Quantity::Controls, "controls"),
    (Quantity::Equalities, "equalities"),
    (Quantity::HeldPlaces, "held_places"),
    (Quantity::JointForces, "joint_forces"),
    (Quantity::BodyForces, "body_forces"),
    (Quantity::Masses, "masses"),
    (Quantity::Rotors, "rotors"),
    (Quantity::Batteries, "batteries"),
    (Quantity::Record, "record"),
    (Quantity::SensorValues, "sensor_values"),
    (Quantity::SensorFaults, "sensor_faults"),
    (Quantity::Variation, "variation"),
    (Quantity::Properties, "properties"),
    (Quantity::Air, "air"),
];

impl State {
    /// Its numbers by what they are. Names that are not known are left out.
    pub fn quantities(&self) -> impl Iterator<Item = (Quantity, &[f64])> {
        QUANTITIES.iter().filter_map(|(quantity, name)| {
            self.numbers.get(*name).map(|numbers| (*quantity, &numbers[..]))
        })
    }
}

/// Numbers of 32 bits get the few digits that they need, which halves the text.
fn short<S: Serializer>(
    numbers: &BTreeMap<String, Vec<f64>>,
    serializer: S,
) -> Result<S::Ok, S::Error> {
    struct Short<'a>(&'a [f64]);

    impl Serialize for Short<'_> {
        fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
            #[allow(clippy::cast_possible_truncation, reason = "it is compared")]
            let single = |number: &f64| *number as f32;
            if self.0.iter().all(|number| f64::from(single(number)) == *number) {
                serializer.collect_seq(self.0.iter().map(single))
            } else {
                serializer.collect_seq(self.0)
            }
        }
    }
    serializer.collect_map(numbers.iter().map(|(name, numbers)| (name, Short(numbers))))
}

/// A line for the socket. `None` if it would be too long.
pub(crate) fn line(message: &impl Serialize, longest: usize) -> Option<Vec<u8>> {
    let mut line = serde_json::to_vec(message).ok()?;
    line.push(b'\n');
    (line.len() <= longest).then_some(line)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Other programs depend on every letter of this.
    #[test]
    fn lines_look_as_the_page_says() {
        let text =
            |message: &Message| String::from_utf8(line(message, LONGEST_MESSAGE).unwrap()).unwrap();
        let point = Point {
            from: 1.0,
            to: 2.0,
            steps: 1024,
            episodes: 2,
            mean_return: Some(3.5),
            reasons: vec![0, 2],
            ..Point::default()
        };
        assert_eq!(
            text(&Message::Points(Points { first: 7, list: vec![point] })),
            "{\"points\":{\"first\":7,\"list\":[{\"from\":1.0,\"to\":2.0,\"steps\":1024,\
             \"episodes\":2,\"mean_return\":3.5,\"mean_length\":null,\"reasons\":[0,2]}]}}\n"
        );
        let state = State {
            numbers: [
                ("positions".into(), vec![f64::from(0.1_f32), 1.0]),
                ("rotors".into(), vec![0.1]),
            ]
            .into(),
            ..State::default()
        };
        assert_eq!(
            text(&Message::State(state)),
            "{\"state\":{\"env\":0,\"episode\":0,\"actions\":0,\"steps\":0,\"returns\":[],\
             \"last\":null,\"numbers\":{\"positions\":[0.1,1.0],\"rotors\":[0.1]}}}\n"
        );
        assert_eq!(text(&Message::End {}), "{\"end\":{}}\n");
        assert_eq!(text(&Message::Problem("no".into())), "{\"problem\":\"no\"}\n");
        for (line, request) in
            [("{\"watch\":5}", Request::Watch(Some(5))), ("{\"watch\":null}", Request::Watch(None))]
        {
            assert_eq!(serde_json::from_str::<Request>(line).unwrap(), request);
            assert_eq!(serde_json::to_string(&request).unwrap(), line);
        }
    }

    #[test]
    fn a_line_that_is_too_long_is_not_sent() {
        assert_eq!(line(&Message::Problem("x".repeat(100)), 100), None);
    }

    #[test]
    fn quantities_are_found_by_their_names() {
        let numbers = QUANTITIES.map(|(_, name)| (name.to_owned(), vec![1.0]));
        let mut state = State { numbers: numbers.into(), ..State::default() };
        state.numbers.insert("something_new".into(), vec![2.0]);
        assert_eq!(state.quantities().count(), QUANTITIES.len());
        assert!(state.quantities().all(|(_, numbers)| numbers == [1.0]));
    }
}
