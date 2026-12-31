use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use rustaerial_session::{Change, LoadRequest, Session};
use rustaerial_watch::{Broadcast, Episode, Options, Point, Progress, State, Training};

use super::*;
use crate::drawn::READABLE;
use crate::scene;
use crate::screen::SMALLEST;
use crate::testing::{LARGE, compare, lines, theme};

fn quadrotor() -> PathBuf {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/quadrotor.xml");
    path.canonicalize().unwrap()
}

/// What a training says after some time. All numbers are exact, so the screens are the same on
/// every machine.
fn seen() -> Seen {
    let training = Training {
        version: 1,
        title: "hover, seed 1".into(),
        process: 4321,
        batch: 1,
        task: "hover".into(),
        model: Some(quadrotor()),
        envs: 1024,
        agents: vec!["chassis".into()],
        threads: 8,
        action_time: 0.02,
        timestep: 0.002,
        contact: "solve".into(),
        sensors: true,
        reasons: ["running", "time", "crashed", "tilted"].map(String::from).into(),
        ..Training::default()
    };
    let point = |number: u32| {
        let time = f64::from(number);
        Point {
            from: 2.0 * time,
            to: 2.0 * time + 2.0,
            steps: if number % 5 == 4 { 0 } else { 524_288 },
            episodes: 100,
            mean_return: (number % 5 != 4).then_some(400.0 - 12_800.0 / (time + 32.0)),
            mean_length: (number % 5 != 4).then_some(5.0 * time + 20.0),
            reasons: vec![0, u64::from(number), 60 - u64::from(number), 40],
        }
    };
    Seen {
        training: Some(Arc::new(training)),
        points: Arc::new((0..60).map(point).collect()),
        progress: Progress { time: 120.5, steps: 25_165_824, episodes: 6000, idle: 0.0 },
        ..Seen::default()
    }
}

/// An episode of the example, as its training would send it.
fn state(env: usize, episode: u64, steps: u32) -> State {
    let changes = vec![Change::new("actuator/*/control", 3.5)];
    let mut session =
        Session::load(&LoadRequest { changes, ..LoadRequest::file(quadrotor()) }).unwrap();
    session.step(steps.into()).unwrap();
    let copy = session.states().copy(0).unwrap();
    let empty = State::default();
    let names =
        ["positions", "velocities", "controls", "masses", "rotors", "batteries", "variation"];
    let numbers = names.map(|name| {
        let one = State { numbers: [(name.to_owned(), Vec::new())].into(), ..empty.clone() };
        let quantity = one.quantities().next().unwrap().0;
        (name.to_owned(), copy.quantity(quantity).iter().collect())
    });
    State {
        env,
        episode,
        actions: steps / 10,
        steps: steps.into(),
        returns: vec![12.5],
        last: Some(Episode { returns: vec![250.0], actions: 500, reason: 2 }),
        numbers: numbers.into(),
    }
}

fn entry(name: &str, seen: Seen) -> Entry {
    let path = PathBuf::from(format!("/nowhere/{name}.sock"));
    Entry { seen, ..Entry::new(path) }
}

fn trainings(entries: Vec<Entry>) -> Trainings {
    Trainings::of(entries, None, Bell::default())
}

fn shown(trainings: &mut Trainings, size: Size) -> String {
    trainings.update(READABLE);
    lines(trainings.node(size, &theme()), size).join("\n")
}

fn stored(trainings: &mut Trainings, name: &str, size: Size) {
    trainings.update(READABLE);
    compare(name, trainings.node(size, &theme()), size);
}

/// Waits until this can be read. The model is loaded in another thread.
fn wait_for(trainings: &mut Trainings, text: &str) {
    let started = Instant::now();
    while !shown(trainings, LARGE).contains(text) {
        let shown = shown(trainings, LARGE);
        assert!(started.elapsed() < Duration::from_secs(20), "no {text:?} in\n{shown}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

/// Several, each in another way.
fn some() -> Vec<Entry> {
    let mut other = seen();
    let mut training = Training::clone(other.training.as_ref().unwrap());
    training.title = "a race with a title that is too long for a small terminal".into();
    training.envs = 65_536;
    other.training = Some(Arc::new(training));
    other.progress.idle = 7.0;
    let ended = |end| Seen { end: Some(end), ..seen() };
    let newer = "it runs with a newer version of rustaerial".into();
    let mut hangs = entry("5-0", seen());
    hangs.silent = Duration::from_secs(4);
    vec![
        entry("1-0", seen()),
        entry("2-0", other),
        entry("3-0", ended(End::Over)),
        entry("4-0", ended(End::Lost)),
        hangs,
        entry("6-0", Seen { end: Some(End::Impossible(newer)), ..Seen::default() }),
        entry("7-0", Seen::default()),
    ]
}

#[test]
fn screens_are_as_stored() {
    stored(&mut trainings(Vec::new()), "training-none", SMALLEST);
    let mut some = trainings(some());
    for _ in 0..5 {
        some.press(Key::Down);
    }
    stored(&mut some, "training-list", SMALLEST);

    let mut one = trainings(vec![entry("1-0", seen())]);
    one.press(Key::Enter);
    stored(&mut one, "training-numbers", SMALLEST);
    stored(&mut one, "training-numbers-large", LARGE);
    one.press(Key::Tab);
    one.entries[0].seen.state = Some(Arc::new(state(0, 3, 0)));
    wait_for(&mut one, "position/z");
    one.entries[0].seen.state = Some(Arc::new(state(0, 3, 100)));
    wait_for(&mut one, "10 ");
    wait_for(&mut one, "0.2 s");
    stored(&mut one, "training-env", SMALLEST);
    stored(&mut one, "training-env-large", LARGE);
}

#[test]
fn an_environment_is_chosen_with_keys() {
    let mut one = trainings(vec![entry("1-0", seen())]);
    one.press(Key::Enter);
    let env = |one: &Trainings| one.open.as_ref().map(|(_, view)| view.watched()).unwrap();
    assert_eq!(env(&one), None);
    one.press(Key::Right);
    assert_eq!(env(&one), Some(1));
    for key in "e7x0".chars().map(Key::Char) {
        assert!(one.press(key));
    }
    assert!(shown(&mut one, SMALLEST).contains("environment: 70"));
    one.press(Key::Enter);
    assert_eq!(env(&one), Some(70));
    one.press(Key::Char('e'));
    one.paste("99999999999999999999\n");
    one.press(Key::Backspace);
    one.press(Key::Enter);
    assert_eq!(env(&one), Some(1023));
    one.press(Key::Right);
    assert_eq!(env(&one), Some(1023));
    for key in [Key::Char('e'), Key::Char('3'), Key::Escape, Key::Left] {
        one.press(key);
    }
    assert_eq!(env(&one), Some(1022));
    // The training goes on with fewer.
    let mut training = Training::clone(one.entries[0].seen.training.as_ref().unwrap());
    (training.envs, training.batch) = (8, 2);
    one.entries[0].seen.training = Some(Arc::new(training));
    shown(&mut one, SMALLEST);
    assert_eq!(env(&one), Some(7));
    one.press(Key::Tab);
    assert_eq!(env(&one), None);
    one.press(Key::Escape);
    assert!(shown(&mut one, SMALLEST).contains("Trainings on this machine"));
}

/// A training flies by itself. Keys that would do it instead say so.
#[test]
fn a_training_cannot_be_flown() {
    let mut one = trainings(vec![entry("1-0", seen())]);
    one.press(Key::Enter);
    one.press(Key::Tab);
    one.entries[0].seen.state = Some(Arc::new(state(0, 3, 0)));
    wait_for(&mut one, "position/z");
    for key in ['F', '8'] {
        assert!(one.press(Key::Char(key)));
        wait_for(&mut one, "simulated by another program, so here it can only be watched");
        assert!(!shown(&mut one, SMALLEST).contains("Autopilot"));
        one.press(Key::Escape);
        assert!(!shown(&mut one, SMALLEST).contains("only be watched"));
    }
}

#[test]
fn what_cannot_be_shown_is_explained() {
    let with = |change: &dyn Fn(&mut Training)| {
        let mut seen = seen();
        let mut training = Training::clone(seen.training.as_ref().unwrap());
        change(&mut training);
        seen.training = Some(Arc::new(training));
        seen.state = Some(Arc::new(state(0, 1, 0)));
        let mut one = trainings(vec![entry("1-0", seen)]);
        one.press(Key::Enter);
        one.press(Key::Tab);
        one
    };
    wait_for(&mut with(&|training| training.model = None), "no model file");
    wait_for(&mut with(&|training| training.model = Some("drone.xml".into())), "did not say where");
    wait_for(&mut with(&|training| training.model = Some("/no/drone.xml".into())), "/no/drone.xml");
    wait_for(&mut with(&|training| training.timestep = -1.0), "timestep");
    let mut changed = with(&|training| training.model_changed = Some(5));
    wait_for(&mut changed, "was changed since");
    wait_for(&mut changed, "position/z");
    changed.press(Key::Escape);
    assert!(!shown(&mut changed, LARGE).contains("was changed since"));
    // The state of another model.
    let mut wrong = State::clone(changed.entries[0].seen.state.as_ref().unwrap());
    wrong.numbers.insert("positions".into(), vec![1.0; 3]);
    changed.entries[0].seen.state = Some(Arc::new(wrong));
    wait_for(&mut changed, "another model");
}

#[test]
fn the_one_that_was_named_is_shown_when_it_comes() {
    for name in ["SEED 1", "4321", "/nowhere/1-0.sock"] {
        let mut waiting = Trainings::of(Vec::new(), Some(name.into()), Bell::default());
        assert!(shown(&mut waiting, SMALLEST).contains("Waiting for a training"));
        waiting.entries.push(entry("1-0", Seen::default()));
        shown(&mut waiting, SMALLEST);
        assert!(waiting.open.is_none());
        waiting.entries[0].seen = seen();
        assert!(shown(&mut waiting, SMALLEST).contains("Return of an episode"), "{name}");
    }
    let mut other = Trainings::of(vec![entry("1-0", seen())], Some("race".into()), Bell::default());
    assert!(shown(&mut other, SMALLEST).contains("Waiting for a training"));
    other.press(Key::Escape);
    assert!(!shown(&mut other, SMALLEST).contains("Waiting for a training"));
}

#[test]
fn those_that_were_never_there_are_forgotten() {
    let mut entries = some();
    entries.insert(0, entry("0-0", Seen { end: Some(End::Nobody), ..Seen::default() }));
    let mut some = trainings(entries);
    some.list.at = 2;
    some.open(2);
    shown(&mut some, SMALLEST);
    assert_eq!((some.entries.len(), some.list.at), (7, 1));
    assert_eq!(some.open.as_ref().map(|(place, _)| *place), Some(1));
    // Of many that are over, the newest stay.
    let over = |_| entry("9-9", Seen { end: Some(End::Over), ..seen() });
    some.entries.extend((0..200).map(over));
    shown(&mut some, SMALLEST);
    let over = some.entries.iter().filter(|entry| entry.seen.end.is_some()).count();
    assert_eq!(over, MOST);
}

/// It is tried again as long as the training is there.
#[test]
fn one_with_too_many_watchers_is_seen_when_there_is_room() {
    let place = tempfile::tempdir().unwrap();
    let folder = Folder::at(place.path().join("t"));
    let options = Options { title: "a full one".into(), folder: Some(folder.clone()) };
    let broadcast = Broadcast::open(options).unwrap();
    let attach = |_| Watcher::attach(broadcast.path(), || {}).unwrap();
    let others: Vec<Watcher> = (0..16).map(attach).collect();
    let started = Instant::now();
    let wait = |is_so: &mut dyn FnMut() -> bool| {
        while !is_so() {
            assert!(started.elapsed() < Duration::from_secs(20));
            std::thread::sleep(Duration::from_millis(20));
        }
    };
    wait(&mut || others.iter().all(|other| other.seen().training.is_some()));
    let mut all = Trainings::of(Vec::new(), None, Bell::default());
    all.folder = Some(folder);
    let mut wait_for = |text: &str| {
        wait(&mut || {
            all.update(Duration::from_millis(200));
            lines(all.node(SMALLEST, &theme()), SMALLEST).join("\n").contains(text)
        });
    };
    wait_for("16 others watch already");
    drop(others);
    wait_for("has not begun");
    // It ended in order, and is not looked for again.
    drop(broadcast);
    wait_for("ended");
    assert_eq!(all.entries.len(), 1);
}

#[test]
fn any_numbers_and_sizes_can_be_drawn() {
    let mut wild = seen();
    let huge = Point {
        from: f64::MAX,
        to: f64::MIN,
        steps: u64::MAX,
        mean_return: Some(-f64::MAX),
        mean_length: Some(f64::MAX),
        reasons: vec![u64::MAX; 9],
        ..Point::default()
    };
    let points = Arc::make_mut(&mut wild.points);
    points.extend([huge.clone(), Point { mean_return: Some(f64::MAX), ..huge }]);
    let mut training = Training::clone(wild.training.as_ref().unwrap());
    training.reasons = vec!["\x1b[2J機\n".repeat(50); 90];
    training.title = "機\u{301}".repeat(5000);
    training.envs = 0;
    wild.training = Some(Arc::new(training));
    wild.end = Some(End::Impossible("x".repeat(9000)));
    for size in [SMALLEST, Size::new(81, 24), LARGE, Size::new(700, 300), Size::new(130, 34)] {
        let mut all = trainings(vec![entry("1-0", wild.clone()), entry("2-0", Seen::default())]);
        shown(&mut all, size);
        all.press(Key::Enter);
        shown(&mut all, size);
        all.press(Key::Tab);
        shown(&mut all, size);
    }
}

#[test]
fn no_key_has_two_meanings() {
    let keys = |table: &'static [crate::keys::Binding<Action>]| {
        table.iter().flat_map(|binding| binding.keys).copied()
    };
    let common = || COMMON.iter().flat_map(|binding| binding.keys).copied();
    let scene = scene::keys::KEYS.iter().flat_map(|binding| binding.keys).copied();
    for mut all in [
        keys(VIEW).chain(common()).chain(scene).collect::<Vec<_>>(),
        keys(LIST).chain(common()).collect(),
    ] {
        let count = all.len();
        all.sort_by_key(ToString::to_string);
        all.dedup();
        assert_eq!(all.len(), count);
    }
}
