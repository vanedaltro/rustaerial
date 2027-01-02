//! Finds steady states of vehicles. Reads a line of JSON for each from its input, such as
//!
//! ```json
//! {"file": "sailplane.xml", "body": 1, "height": 500,
//!  "flight": {"speed": 25, "climb angle": [-0.1, -1, 1]},
//!  "controls": {"fcs/elevator-pos-rad": [0, -0.5, 0.5]}}
//! ```
//!
//! and answers with a line each: whether the state is steady, all free numbers, and what is
//! left. A number that is given is a number. A free one is a list with its start, its lower and its
//! upper limit. The names of `flight` are those of the answers; what is missing is zero, and the
//! height stays. `"speed of"` is `air`, `calibrated air` or `ground`. `controls` are actuators,
//! or names of values of the first aircraft. `"longitudinal": true` only looks at the
//! accelerations in the plane of symmetry. `"set"` changes values of the aircraft before, and
//! `"read"` asks for some of them in the answer.
//!
//! With `"mode"`, the trim is one of the [modes](rustaerial_analysis::modes) of JSBSim. Then `flight`
//! has given numbers only, those at the start, and there are no `controls`. It is `longitudinal`,
//! `full`, `ground`, `turn`, or `{"load factor of a pull-up": 1.5}`, to which `"pairs"` can give
//! other pairs, such as `[["up", "angle of attack"]]`.
//!
//! `conformance/references/trim_with_jsbsim.py` compares the answers with JSBSim.

use std::collections::BTreeMap;
use std::error::Error;
use std::io::{BufRead, stdin};
use std::sync::Arc;

use rustaerial_analysis::modes::{Mode, Move, Vanish};
use rustaerial_analysis::{
    Axes, Control, Evaluator, Flight, Measure, Number, SpeedOf, Trim, Trimmer,
};
use rustaerial_format::load_file;
use rustaerial_model::aircraft::AircraftSpec;
use rustaerial_model::{Model, State};
use serde::Deserialize;
use serde_json::{Map, Value, json};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Question {
    file: String,
    #[serde(default = "first")]
    body: usize,
    #[serde(default)]
    height: f64,
    #[serde(default)]
    flight: BTreeMap<String, Given>,
    #[serde(default, rename = "speed of")]
    speed_of: String,
    #[serde(default)]
    controls: BTreeMap<String, Given>,
    #[serde(default)]
    longitudinal: bool,
    #[serde(default)]
    mode: Option<Asked>,
    #[serde(default)]
    set: BTreeMap<String, f64>,
    #[serde(default)]
    read: Vec<String>,
}

fn first() -> usize {
    1
}

#[derive(Deserialize, Clone, Copy)]
#[serde(untagged)]
enum Given {
    Value(f64),
    Free([f64; 3]),
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Asked {
    Name(String),
    PullUp {
        #[serde(rename = "load factor of a pull-up")]
        load: f64,
        #[serde(default)]
        pairs: Vec<(Wanted, String)>,
    },
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Wanted {
    Name(String),
    Load {
        #[serde(rename = "load factor")]
        load: f64,
    },
}

impl From<Given> for Number {
    fn from(given: Given) -> Self {
        match given {
            Given::Value(value) => Self::Given(value),
            Given::Free([start, lower, upper]) => Self::free(start, lower, upper),
        }
    }
}

fn main() {
    for line in stdin().lock().lines() {
        let answer = line.map_err(Into::into).and_then(|line| answer(&line));
        println!("{}", answer.unwrap_or_else(|error| json!({"error": error.to_string()})));
    }
}

fn answer(line: &str) -> Result<Value, Box<dyn Error>> {
    let question: Question = serde_json::from_str(line)?;
    let loaded = load_file(&question.file)?;
    let model = Arc::new(loaded.model);
    let control = |name: &str| match (model.actuator_named(name), loaded.builder.aircraft()) {
        (Some(actuator), _) => Control::actuator(&model, actuator),
        (None, [aircraft, ..]) => Control::property(&model, 0, aircraft, name),
        (None, []) => Control::actuator(&model, usize::MAX),
    };
    let mut start = State::new(&*model);
    let first = model.bodies().get(question.body).map_or(0, |body| body.positions.start);
    if let Some(height) = start.positions.get_mut(first + 2) {
        *height = question.height;
    }
    let mut trim = Trim::new(&model, question.body, flight_of(&question)?);
    trim.controls.clear();
    for (name, value) in &question.set {
        trim.controls.push(control(name)?.with_value(Number::Given(*value)));
    }
    for (name, value) in &question.controls {
        trim.controls.push(control(name)?.with_value((*value).into()));
    }
    if let Some(asked) = &question.mode {
        // A trim without anything free gives the state that it is asked for.
        trim.axes = Axes { up: true, ..Axes::NONE };
        let begin = Trimmer::new(Arc::clone(&model), &trim)?.find(&start)?.state;
        let Some(aircraft) = loaded.builder.aircraft().first() else {
            return Err("a mode needs an aircraft of JSBSim".into());
        };
        let given = std::mem::take(&mut trim.controls);
        trim = mode_of(asked, &model, aircraft, &begin)?;
        trim.controls.extend(given);
        start = begin;
    } else if question.longitudinal {
        trim.axes = Axes::LONGITUDINAL;
    }
    let found = Trimmer::new(Arc::clone(&model), &trim)?.find(&start)?;
    let values = found.unknowns.iter().map(|value| (value.name.clone(), json!(value.value)));
    let left = found.left.iter().map(|left| (left.name.clone(), json!(left.value)));
    // The values of this moment.
    let mut evaluator = Evaluator::new(Arc::clone(&model));
    evaluator.accelerations(&found.state)?;
    let mut read = Map::new();
    for name in &question.read {
        let measure = loaded.builder.aircraft().first();
        let measure = measure.and_then(|aircraft| Measure::property(0, aircraft, name));
        let value = measure.map(|measure| evaluator.measure(&found.state, question.body, &measure));
        read.insert(name.clone(), json!(value));
    }
    Ok(json!({
        "is steady": found.is_steady(),
        "text": found.to_string(),
        "gravity": model.options().gravity.norm(),
        "values": values.collect::<Map<_, _>>(),
        "left": left.collect::<Map<_, _>>(),
        "read": read,
        "evaluations": found.evaluations,
    }))
}

/// The trim of a mode of JSBSim.
fn mode_of(
    asked: &Asked,
    model: &Arc<Model<f64>>,
    aircraft: &AircraftSpec,
    start: &State<f64>,
) -> Result<Trim, Box<dyn Error>> {
    let (mode, pairs) = match asked {
        Asked::Name(name) => (
            match name.as_str() {
                "longitudinal" => Mode::Longitudinal,
                "full" => Mode::Full,
                "ground" => Mode::Ground,
                "turn" => Mode::Turn,
                other => return Err(format!("there is no mode '{other}'").into()),
            },
            &[][..],
        ),
        Asked::PullUp { load, pairs } => (Mode::PullUp(*load), &pairs[..]),
    };
    let trim = mode.trim(model, 0, aircraft, start)?;
    if pairs.is_empty() {
        return Ok(trim);
    }
    let pairs = pairs.iter().map(|(vanish, by)| Ok((vanish_of(vanish)?, move_of(by)?)));
    let own = Mode::Custom(pairs.collect::<Result<_, String>>()?);
    let mut own = own.trim(model, 0, aircraft, start)?;
    own.flight.pull_up = trim.flight.pull_up;
    Ok(own)
}

fn vanish_of(wanted: &Wanted) -> Result<Vanish, String> {
    let name = match wanted {
        Wanted::Load { load } => return Ok(Vanish::LoadFactor(*load)),
        Wanted::Name(name) => name,
    };
    Ok(match name.as_str() {
        "forward" => Vanish::Forward,
        "side" => Vanish::Side,
        "up" => Vanish::Up,
        "roll" => Vanish::Roll,
        "pitch" => Vanish::Pitch,
        "yaw" => Vanish::Yaw,
        "heading to path" => Vanish::HeadingToPath,
        other => return Err(format!("nothing that vanishes is called '{other}'")),
    })
}

fn move_of(name: &str) -> Result<Move, String> {
    Ok(match name {
        "throttle" => Move::Throttle,
        "sideslip" => Move::Sideslip,
        "angle of attack" => Move::AngleOfAttack,
        "elevator" => Move::Elevator,
        "aileron" => Move::Aileron,
        "rudder" => Move::Rudder,
        "pitch trim" => Move::PitchTrim,
        "roll trim" => Move::RollTrim,
        "yaw trim" => Move::YawTrim,
        "height" => Move::Height,
        "pitch" => Move::PitchAngle,
        "bank" => Move::Bank,
        "climb angle" => Move::PathAngle,
        "track" => Move::Heading,
        other => return Err(format!("a mode moves no '{other}'")),
    })
}

fn flight_of(question: &Question) -> Result<Flight, String> {
    let mut flight = Flight::level(0.0);
    flight.angle_of_attack = Number::Given(0.0);
    flight.bank = Number::Given(0.0);
    flight.track = Number::Given(0.0);
    flight.speed_of = match question.speed_of.as_str() {
        "" | "air" => SpeedOf::Air,
        "calibrated air" => SpeedOf::CalibratedAir,
        "ground" => SpeedOf::Ground,
        other => return Err(format!("the speed is never of '{other}'")),
    };
    for (name, value) in &question.flight {
        let place = match name.as_str() {
            "height" => &mut flight.height,
            "speed" => &mut flight.speed,
            "climb angle" => &mut flight.climb,
            "track" => &mut flight.track,
            "angle of attack" => &mut flight.angle_of_attack,
            "sideslip" => &mut flight.sideslip,
            "bank" => &mut flight.bank,
            "turn rate" => &mut flight.turn_rate,
            "pull-up rate" => &mut flight.pull_up,
            other => return Err(format!("a flight has no '{other}'")),
        };
        *place = (*value).into();
    }
    Ok(flight)
}
