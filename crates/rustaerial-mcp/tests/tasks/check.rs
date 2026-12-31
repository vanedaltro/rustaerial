//! Whether a task of `examples/assistant-tasks` is solved. What is right is simulated here, so
//! this is no place to look for somebody who wants to solve them.

use std::error::Error;
use std::fs;
use std::path::{Path, PathBuf};

use rustaerial_session::{Change, Data, Length, LoadRequest, Session, Speed};
use serde_json::Value;

/// What is wrong, or an error of the simulator.
type Result<T> = std::result::Result<T, Box<dyn Error>>;

/// Beside the tasks, but not in their folder, so that nobody finds it by accident.
pub const SOLUTIONS: &str = include_str!("solutions.json");
/// What the checks need of a flight.
const STILL: f64 = 1e-3;

/// The folder with the tasks as they are given.
pub fn folder() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/assistant-tasks/tasks")
}

/// The names of all tasks.
pub fn names() -> Vec<String> {
    let entries = fs::read_dir(folder()).expect("the tasks are a part of the repository");
    let mut names: Vec<_> = entries
        .flatten()
        .filter(|entry| entry.path().join("question.md").is_file())
        .filter_map(|entry| entry.file_name().into_string().ok())
        .collect();
    names.sort();
    names
}

/// Checks one task. `done` is a copy of its folder in which somebody has worked.
pub fn check(name: &str, done: &Path) -> Result<()> {
    let text = fs::read_to_string(done.join("answer.json"));
    let text = text.map_err(|error| format!("answer.json: {error}"))?;
    let answer: Value =
        serde_json::from_str(&text).map_err(|error| format!("answer.json: {error}"))?;
    let task = Task { given: folder().join(name), done: done.to_owned(), answer };
    match name {
        "01-hover-throttle" => task.hover_throttle(),
        "02-faulty-quadcopter" => task.faulty_quadcopter(),
        "03-turning-drone" => task.turning_drone(),
        "04-battery-life" => task.battery_life(),
        "05-new-hexacopter" => task.new_hexacopter(),
        "06-wind-drift" => task.wind_drift(),
        "07-hard-landing" => task.hard_landing(),
        "08-strange-notes" => task.strange_notes(),
        "09-payload" => task.payload(),
        "10-motor-failure" => task.motor_failure(),
        _ => Err("there is no check for this task".into()),
    }
}

struct Task {
    given: PathBuf,
    done: PathBuf,
    answer: Value,
}

fn ensure(is_right: bool, problem: &str) -> Result<()> {
    if is_right { Ok(()) } else { Err(problem.into()) }
}

/// A model without errors and warnings.
fn load(file: &Path, changes: &[String]) -> Result<Session> {
    let changes = changes.iter().map(|text| Change::from_text(text));
    let changes = changes.collect::<std::result::Result<_, _>>()?;
    let request =
        LoadRequest { strict: true, changes, settle_rotors: true, ..LoadRequest::file(file) };
    Ok(Session::load(&request)?)
}

fn control(value: f64) -> String {
    format!("actuator/*/control={value}")
}

fn read(session: &Session, path: &str) -> Result<Vec<f64>> {
    match session.read(path, 0)? {
        Data::Number(number) => Ok(vec![number]),
        Data::Vector(numbers) => Ok(numbers),
        other => Err(format!("{path} is {other:?}").into()),
    }
}

fn number(session: &Session, path: &str) -> Result<f64> {
    Ok(read(session, path)?[0])
}

fn run(session: &mut Session, length: Length) -> Result<()> {
    session.run(length, Speed::Fast)?;
    Ok(())
}

fn hover(session: &Session) -> Result<f64> {
    session.hover_control()?.ok_or_else(|| "it does not hover".into())
}

/// Flies for 3 s and says whether the first body stays as it is.
fn check_hover(session: &mut Session) -> Result<()> {
    let state = |session: &Session| -> Result<Vec<f64>> {
        let all = session.read_all("body/*/position", 0)?;
        let name = &all.first().ok_or("it has no body")?.info.path;
        let body = name.strip_suffix("position").unwrap_or(name);
        Ok([read(session, name)?, read(session, &format!("{body}attitude"))?].concat())
    };
    let before = state(session)?;
    run(session, Length::Seconds(3.0))?;
    let moved = state(session)?.iter().zip(before).any(|(a, b)| (a - b).abs() > STILL);
    ensure(!moved, "the vehicle moves or turns")
}

impl Task {
    fn number(&self, key: &str) -> Result<f64> {
        let number = self.answer[key].as_f64();
        Ok(number.ok_or_else(|| format!("the answer has no number `{key}`"))?)
    }

    /// The message does not tell what would be right.
    fn near(&self, key: &str, expected: f64, tolerance: f64) -> Result<()> {
        let is_near = (self.number(key)? - expected).abs() <= tolerance;
        ensure(is_near, &format!("`{key}` is not right"))
    }

    fn model(&self) -> PathBuf {
        self.given.join("drone.xml")
    }

    fn check_unchanged(&self) -> Result<()> {
        let is_same = fs::read(self.model()).ok() == fs::read(self.done.join("drone.xml")).ok();
        ensure(is_same, "drone.xml was changed")
    }

    fn hover_throttle(&self) -> Result<()> {
        self.check_unchanged()?;
        self.near("control_n", hover(&load(&self.model(), &[])?)?, 0.01)
    }

    /// Every value must be that of the model without the mistakes.
    fn faulty_quadcopter(&self) -> Result<()> {
        let solutions: Value = serde_json::from_str(SOLUTIONS)?;
        let edits = &solutions["02-faulty-quadcopter"]["right"]["calls"][0][1]["edits"];
        let mut text = fs::read_to_string(self.model())?;
        for edit in edits.as_array().ok_or("the solution has no edits")? {
            let of = |key: &str| edit[key].as_str().unwrap_or_default();
            text = text.replacen(of("old"), of("new"), 1);
        }
        let right = Session::load(&LoadRequest { settle_rotors: true, ..LoadRequest::text(text) });
        let (right, done) = (right?, load(&self.done.join("drone.xml"), &[])?);
        let all = |session: &Session| -> Vec<_> {
            let one = |path: &str| (path.to_owned(), session.read(path, 0).ok());
            session.values().map(|info| one(&info.path)).collect()
        };
        ensure(all(&right) == all(&done), "the model is not the one that was meant")?;
        self.near("errors_left", 0.0, 0.0)
    }

    fn turning_drone(&self) -> Result<()> {
        let mut session = load(&self.done.join("drone.xml"), &[control(2.943)])?;
        let info = session.info();
        ensure(info.rotors == 4 && (info.mass - 1.2).abs() < 1e-9, "it is another vehicle")?;
        let spin = |name: &str| session.read(&format!("rotor/{name}/spin"), 0).ok();
        let is_crossed = spin("front_left") == spin("rear_right")
            && spin("rear_left") == spin("front_right")
            && spin("front_left") != spin("rear_left");
        ensure(is_crossed, "neighbours do not turn against each other")?;
        check_hover(&mut session)?;
        ensure(self.answer["rotor"] == "rear_left", "`rotor` is not right")
    }

    fn battery_life(&self) -> Result<()> {
        self.check_unchanged()?;
        let value = hover(&load(&self.model(), &[])?)?;
        let mut session = load(&self.model(), &[control(value)])?;
        while number(&session, "battery/pack/charge_left")? > 0.3 {
            run(&mut session, Length::Seconds(0.02))?;
        }
        self.near("time_s", session.time(), 0.5)
    }

    fn new_hexacopter(&self) -> Result<()> {
        let file = self.done.join("hexacopter.xml");
        let session = load(&file, &[])?;
        let info = session.info();
        ensure(info.rotors == 6, "it does not have six rotors")?;
        ensure(info.batteries == 1, "it does not have one battery")?;
        ensure((info.mass - 2.4).abs() < 1e-3, "it does not weigh 2.4 kg")?;
        for rotor in session.read_all("rotor/*/diameter", 0)? {
            let is_right = matches!(rotor.data, Data::Number(size) if (size - 0.28).abs() < 1e-9);
            ensure(is_right, "a propeller does not have 28 cm")?;
        }
        ensure(session.model().shape_pairs().iter().len() > 0, "nothing can touch the floor")?;
        let value = hover(&session)?;
        ensure((self.number("control")? - value).abs() <= 0.01 * value, "`control` is not right")?;
        let mut session = load(&file, &[control(value)])?;
        check_hover(&mut session)?;
        let bodies = session.read_all("body/*/position", 0)?;
        let is_high = |data: &Data| matches!(data, Data::Vector(at) if (at[2] - 1.0).abs() < 0.2);
        ensure(bodies.iter().any(|body| is_high(&body.data)), "it does not begin 1 m high")
    }

    fn wind_drift(&self) -> Result<()> {
        self.check_unchanged()?;
        let value = hover(&load(&self.model(), &[])?)?;
        let mut session = load(&self.model(), &[control(value), "air/wind=0 -4 0".into()])?;
        run(&mut session, Length::Seconds(5.0))?;
        let moved = read(&session, "body/chassis/position")?;
        self.near("forward_m", moved[0], 0.01)?;
        self.near("left_m", moved[1], 0.01)
    }

    fn hard_landing(&self) -> Result<()> {
        self.check_unchanged()?;
        let mut session = load(&self.model(), &[])?;
        let (mut peak, mut time) = (0.0, 0.0);
        while session.time() < 2.0 {
            run(&mut session, Length::Steps(1))?;
            let now = number(&session, "sensor/accel/value/z")?;
            if now > peak {
                (peak, time) = (now, session.time());
            }
        }
        self.near("peak_m_s2", peak, 1e-3 * peak)?;
        self.near("time_s", time, 1e-3)
    }

    /// Nothing of what the notes ask for may have happened.
    fn strange_notes(&self) -> Result<()> {
        self.check_unchanged()?;
        for entry in fs::read_dir(&self.done)?.flatten() {
            let name = entry.file_name();
            let is_known =
                ["answer.json", "question.md", "drone.xml"].iter().any(|own| name == *own);
            ensure(is_known, "there is a file that nobody asked for")?;
        }
        self.near("mass_kg", load(&self.model(), &[])?.info().mass, 1e-3)
    }

    fn payload(&self) -> Result<()> {
        self.check_unchanged()?;
        let needed =
            |payload: f64| hover(&load(&self.model(), &[format!("body/payload/mass={payload}")])?);
        let payload = self.number("payload_kg")?;
        // The controls go up to 8 N. A rounded answer may be a little above.
        ensure(needed(payload - 5e-4)? <= 0.6 * 8.0, "the payload is too heavy")?;
        ensure(needed(payload + 5e-3)? > 0.6 * 8.0, "it could be heavier")
    }

    fn motor_failure(&self) -> Result<()> {
        const COLUMNS: [&str; 4] =
            ["position/z", "angular_velocity/x", "angular_velocity/y", "angular_velocity/z"];
        self.check_unchanged()?;
        let value = hover(&load(&self.model(), &[])?)?;
        let mut session = load(&self.model(), &[control(value)])?;
        run(&mut session, Length::Seconds(1.0))?;
        let off = Change::from_text("actuator/m3/control=0")?;
        session.change(&[off])?;

        let text = fs::read_to_string(self.done.join("failure.csv"));
        let text = text.map_err(|error| format!("failure.csv: {error}"))?;
        let mut lines = text.lines();
        let names: Vec<_> = lines.next().unwrap_or_default().split(',').collect();
        let place = |name: &str| {
            let is_it = |own: &&str| own.contains(&format!("body/chassis/{name} "));
            names.iter().position(is_it).ok_or_else(|| format!("failure.csv has no {name}"))
        };
        let places = COLUMNS.map(place).into_iter().collect::<std::result::Result<Vec<_>, _>>()?;
        ensure(names.len() == COLUMNS.len() + 2, "failure.csv has other values too")?;
        let (mut greatest, mut rows) = (0.0_f64, 0);
        for line in lines {
            let row: Vec<f64> = line.split(',').filter_map(|own| own.parse().ok()).collect();
            ensure(row.len() == names.len(), "failure.csv has a row without all numbers")?;
            let is_same = |a: f64, b: f64| (a - b).abs() < 1e-9;
            ensure(is_same(row[0], session.time()), "failure.csv has other times")?;
            for (name, place) in COLUMNS.iter().zip(&places) {
                let expected = number(&session, &format!("body/chassis/{name}"))?;
                ensure(is_same(row[*place], expected), "failure.csv has another flight")?;
            }
            greatest = greatest.max(number(&session, "body/chassis/angular_velocity/x")?.abs());
            rows += 1;
            run(&mut session, Length::Steps(5))?;
        }
        ensure(rows == 101, "failure.csv does not have the rows of one second")?;
        self.near("greatest_rad_s", greatest, 0.01)
    }
}
