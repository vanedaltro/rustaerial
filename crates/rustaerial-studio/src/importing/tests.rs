use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

use rustaerial_session::{
    BatterySettings, ImportRequest, LoadRequest, MotorSettings, Session, import_cad,
};

use super::*;

const EXAMPLE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples/cad/quadcopter.step");

fn open(path: &Path) -> Importing {
    let mut importing = Importing::open(path, || {}).unwrap();
    wait(&mut importing, Importing::is_ready);
    importing
}

/// Updates until something is so.
fn wait(importing: &mut Importing, is_so: impl Fn(&Importing) -> bool) {
    let started = Instant::now();
    while !is_so(importing) {
        importing.update();
        assert!(started.elapsed() < Duration::from_secs(60), "{:?}", importing.problem());
        std::thread::sleep(Duration::from_millis(2));
    }
}

/// Writes the model, and returns where it is.
fn write(importing: &mut Importing) -> PathBuf {
    importing.write();
    wait(importing, |own| own.written.is_some() || own.problem().is_some());
    assert_eq!(importing.problem(), None);
    importing.take_written().unwrap()
}

fn content(importing: &Importing, key: Key) -> Content {
    importing.fields().into_iter().find(|field| field.key == key).unwrap().content
}

/// All files in a folder, with the slashes and the paths to the CAD file taken out.
fn files(folder: &Path) -> BTreeMap<PathBuf, Vec<u8>> {
    let mut found = BTreeMap::new();
    let mut folders = vec![folder.to_owned()];
    while let Some(next) = folders.pop() {
        for entry in std::fs::read_dir(next).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                folders.push(path);
            } else {
                let bytes = std::fs::read(&path).unwrap();
                found.insert(path.strip_prefix(folder).unwrap().to_owned(), bytes);
            }
        }
    }
    found
}

fn rotor(importing: &Importing, name: &str) -> Thing {
    importing.things().into_iter().find(|row| row.name == name).unwrap().thing
}

/// The scenario of the specification: the user corrects the axis of a suggested rotor.
/// The model has it, and the command makes the same files of the same settings.
#[test]
fn a_corrected_axis_is_in_the_model() {
    if !rustaerial_render::can_test() {
        return;
    }
    let folder = tempfile::tempdir().unwrap();
    let mut importing = open(Path::new(EXAMPLE));
    assert_eq!(importing.things().iter().filter(|row| !row.is_confirmed).count(), 4);
    importing.accept(Page::Parts);
    importing.accept(Page::Things);
    importing.go_to(Page::Things);
    let thing = rotor(&importing, "front_left");
    importing.choose_thing(Some(thing));
    // Tilted to the left, as a person types it.
    importing.set(Key::Axis(1), "-0.75");
    importing.set(Key::Diameter, "130");
    assert_eq!(content(&importing, Key::Axis(1)), Content::Text("-0.75".into()));

    importing.set_folder(folder.path().join("app"));
    let path = write(&mut importing);
    // The thrust goes along z of the actuator's place: 0, -0.6, 0.8.
    let session = Session::load(&LoadRequest::file(&path)).unwrap();
    let rotors = session.model().rotors();
    let axis = rotors.iter().find(|own| own.position.x > 0.0 && own.position.y > 0.0).unwrap().axis;
    let expected = Vec3::new(0.0, -0.6, 0.8);
    assert!((axis - expected).norm() < 1e-9, "{axis:?}");

    // The command, with the settings that the app wrote.
    let settings = folder.path().join("app/quadcopter.import.toml");
    let request = ImportRequest {
        output: Some(folder.path().join("command")),
        ..ImportRequest::file(settings)
    };
    import_cad(&request).unwrap();
    let (app, command) = (files(&folder.path().join("app")), files(&folder.path().join("command")));
    assert!(app.len() >= 3);
    assert_eq!(app, command);
}

/// Without any change, agreeing with everything is what `--accept` does.
#[test]
fn agreeing_with_everything_is_the_same_as_the_command() {
    if !rustaerial_render::can_test() {
        return;
    }
    let folder = tempfile::tempdir().unwrap();
    let mut importing = open(Path::new(EXAMPLE));
    importing.accept(Page::Parts);
    importing.accept(Page::Things);
    importing.set_folder(folder.path().join("app"));
    write(&mut importing);
    let request = ImportRequest {
        output: Some(folder.path().join("command")),
        accept: true,
        ..ImportRequest::file(EXAMPLE)
    };
    import_cad(&request).unwrap();
    let (mut app, command) =
        (files(&folder.path().join("app")), files(&folder.path().join("command")));
    // The command also writes down the axes, which are those that count without them.
    let settings = Path::new("quadcopter.import.toml");
    let text = |files: &BTreeMap<PathBuf, Vec<u8>>| {
        let text = String::from_utf8(files[settings].clone()).unwrap();
        Settings::from_toml(&text).unwrap()
    };
    let same = Settings { axes: text(&command).axes, ..text(&app) };
    assert_eq!(same, text(&command));
    app.insert(settings.into(), command[settings].clone());
    assert_eq!(app, command);
}

#[test]
fn files_are_only_replaced_after_a_question() {
    if !rustaerial_render::can_test() {
        return;
    }
    let folder = tempfile::tempdir().unwrap();
    let mut importing = open(Path::new(EXAMPLE));
    importing.set_folder(folder.path().to_owned());
    let path = folder.path().join("quadcopter.xml");
    std::fs::write(&path, "mine").unwrap();
    let ask = |importing: &mut Importing| {
        importing.write();
        wait(importing, |own| own.in_the_way().is_some());
        assert_eq!(importing.in_the_way().unwrap(), std::slice::from_ref(&path));
    };
    ask(&mut importing);
    importing.replace(false);
    assert!(importing.in_the_way().is_none());
    assert_eq!(std::fs::read(&path).unwrap(), b"mine");
    ask(&mut importing);
    importing.replace(true);
    wait(&mut importing, |own| own.written.is_some());
    assert!(std::fs::read_to_string(&path).unwrap().contains("<mujoco"));
}

/// The settings beside a model name the drawing as seen from there, so another folder that is
/// chosen while the model is made needs others. The second one is deeper: too many `..` would
/// end at the root of the disk and be right by chance.
#[test]
fn another_folder_counts_while_the_model_is_made() {
    if !rustaerial_render::can_test() {
        return;
    }
    let folder = tempfile::tempdir().unwrap();
    let mut importing = open(Path::new(EXAMPLE));
    importing.set_folder(folder.path().join("other"));
    importing.write();
    assert_eq!(importing.busy().as_deref(), Some("Making the model"));
    importing.set_folder(folder.path().join("a/b/c/d"));
    wait(&mut importing, |own| own.written.is_some() || own.problem().is_some());
    assert_eq!(importing.problem(), None);
    let written = importing.take_written().unwrap();
    assert_eq!(written, folder.path().join("a/b/c/d/quadcopter.xml"));
    assert!(!folder.path().join("other").exists());
    let again = Source::open(folder.path().join("a/b/c/d/quadcopter.import.toml")).unwrap();
    assert_eq!(again.path.canonicalize().unwrap(), Path::new(EXAMPLE).canonicalize().unwrap());
}

/// 60 open parts have a note each. What is said about the whole vehicle must not be behind them.
#[test]
fn notes_about_the_whole_vehicle_come_first() {
    let block = |number: usize, faces: &[&str]| {
        let mut text = format!("o block{number}\n");
        for corner in 0..8_usize {
            let [x, y, z] = [0, 1, 2].map(|bit| corner >> bit & 1);
            let _ = writeln!(text, "v {} {y} {z}", 2 * number + x);
        }
        for face in faces {
            let corners = face.split(' ').map(|own| own.parse::<usize>().unwrap() + 8 * number);
            let corners: Vec<String> = corners.map(|own| own.to_string()).collect();
            let _ = writeln!(text, "f {}", corners.join(" "));
        }
        text
    };
    let faces = ["1 3 4 2", "5 6 8 7", "1 2 6 5", "3 7 8 4", "1 5 7 3", "2 4 8 6"];
    let open: String = (1..=60).map(|number| block(number, &faces[1..])).collect();
    let text = block(0, &faces) + &open;
    let settings = Settings::from_toml("unit = { length = \"cm\" }").unwrap();
    let watch = Watch::default();
    let assembly = rustaerial_cad::read_bytes("a.obj", text.as_bytes(), &settings, &watch).unwrap();
    let plan = draft(&assembly, &settings).unwrap();
    let whole = plan.notes.iter().filter(|note| note.part.is_none()).count();
    assert!(whole >= 2 && plan.notes.len() == 60 + whole);
    let lines = notes(&plan);
    assert!(lines[..whole].iter().any(|line| line.contains("cannot fly")), "{lines:?}");
    assert!(lines[whole].starts_with("part 'block"));
    assert_eq!(lines.len(), MOST_NOTES + 1);
    assert_eq!(
        lines[MOST_NOTES],
        format!("{} more about parts, which `rustaerial import` shows", 10 + whole)
    );
}

/// The example says millimetres. Whoever says inches gets everything 25.4 times as large, also
/// what was marked before.
#[test]
fn another_unit_changes_everything() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut importing = open(Path::new(EXAMPLE));
    let before = importing.size().unwrap();
    importing.go_to(Page::Things);
    let thing = rotor(&importing, "front_left");
    importing.choose_thing(Some(thing));
    importing.set(Key::Place(0), "90");
    importing.set(Key::Unit, "nonsense");
    let inch = Unit::ALL.into_iter().find(|unit| (unit.metres() - 0.0254).abs() < 1e-12).unwrap();
    let millimetre =
        Unit::ALL.into_iter().find(|unit| (unit.metres() - 0.001).abs() < 1e-12).unwrap();
    importing.set(Key::Unit, &inch.to_string());
    // Stopped, it is as before.
    assert!(importing.busy().is_some());
    importing.stop();
    assert_eq!((importing.busy(), importing.settings().unit.is_none()), (None, true));
    importing.set(Key::Unit, &inch.to_string());
    wait(&mut importing, Importing::is_ready);
    let after = importing.size().unwrap();
    for (before, after) in before.iter().zip(after) {
        assert!((after / before - 25.4).abs() < 1e-6, "{before} {after}");
    }
    let own = &importing.settings().rotors[0];
    assert!((own.position[0] - 0.09 * 25.4).abs() < 1e-9 && own.confirmed);
    // And back, to the number that was typed.
    importing.set(Key::Unit, &millimetre.to_string());
    wait(&mut importing, Importing::is_ready);
    importing.choose_thing(Some(thing));
    assert_eq!(content(&importing, Key::Place(0)), Content::Text("90".into()));
}

#[test]
fn an_import_can_be_stopped_and_tells_when_it_is_ready() {
    if !rustaerial_render::can_test() {
        return;
    }
    let told = Arc::new(AtomicUsize::new(0));
    let theirs = Arc::clone(&told);
    let tell = move || {
        theirs.fetch_add(1, Ordering::SeqCst);
    };
    let mut importing = Importing::open(Path::new(EXAMPLE), tell).unwrap();
    assert!(importing.busy().unwrap().contains("quadcopter.step"));
    importing.stop();
    assert!(importing.busy().is_none() && !importing.is_open());
    let started = Instant::now();
    while told.load(Ordering::SeqCst) == 0 {
        assert!(started.elapsed() < Duration::from_secs(60));
        std::thread::sleep(Duration::from_millis(2));
    }
    // What the thread says after that changes nothing.
    assert!(!importing.update() && importing.problem().is_none());

    let mut importing = Importing::open(Path::new("no/such.step"), || {}).unwrap();
    wait(&mut importing, |own| own.problem().is_some());
    assert!(importing.problem().unwrap().contains("such.step"));
    let error = Importing::open(Path::new("no/such.import.toml"), || {}).unwrap_err();
    assert!(error.to_string().contains("such.import.toml"));
}

#[test]
fn everything_can_be_marked_by_hand() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut importing = open(Path::new(EXAMPLE));
    importing.go_to(Page::Things);
    let all = importing.things().len();
    let part = |importing: &Importing, name: &str| {
        importing.parts().iter().position(|row| row.name == name).unwrap()
    };
    let battery = part(&importing, "battery");
    importing.choose_part(Some(battery));
    importing.add(Kind::Joint);
    assert_eq!(importing.chosen_thing(), Some(Thing::Joint(0)));
    importing.set(Key::Toward, "+y");
    importing.set(Key::From, "-45");
    importing.set(Key::To, "45");
    importing.set(Key::Place(2), "34");
    let joint = &importing.settings().joints[0];
    assert_eq!((joint.axis, joint.position[2]), ([0.0, 1.0, 0.0], 0.034));
    let [from, to] = joint.range.unwrap();
    assert!((to - std::f64::consts::FRAC_PI_4).abs() < 1e-15 && (from + to).abs() < 1e-15);
    importing.add(Kind::Sensor);
    importing.set(Key::SensorKind, "GPS");
    importing.set(Key::Name, "roof");
    let motor = part(&importing, "motor rear left");
    importing.choose_part(Some(motor));
    importing.add(Kind::Rotor);
    importing.set(Key::Spin, "Clockwise");
    importing.reverse();
    assert_eq!(importing.settings().rotors.last().unwrap().axis[2], -1.0);
    assert_eq!(importing.things().len(), all + 3);
    importing.remove();
    assert_eq!((importing.things().len(), importing.chosen_thing()), (all + 2, None));

    // Mistakes are explained at the field, and change nothing.
    importing.choose_thing(Some(Thing::Joint(0)));
    let before = importing.settings().clone();
    importing.set(Key::Place(0), "ten");
    assert_eq!(importing.wrong(Key::Place(0)), Some("'ten' is not a number"));
    importing.set(Key::Place(0), "");
    assert_eq!(importing.wrong(Key::Place(0)), Some("a number is needed"));
    importing.set(Key::Name, " ");
    assert!(importing.wrong(Key::Name).is_some() && importing.wrong(Key::Place(0)).is_none());
    assert_eq!(*importing.settings(), before);
    // What cannot be is explained by the draft: an axis without a direction.
    importing.set(Key::Axis(1), "0");
    wait(&mut importing, Importing::is_ready);
    assert!(importing.draft().unwrap().unwrap_err().to_string().contains("joint_1"));
    importing.set(Key::Axis(1), "1");
    wait(&mut importing, Importing::is_ready);
    let bodies = importing.draft().unwrap().unwrap().bodies.len();
    assert_eq!(bodies, 2);
}

/// 0.6 kg on the scale, of which the battery has 0.19 kg.
#[test]
fn masses_and_the_drive_are_typed_as_people_know_them() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut importing = open(Path::new(EXAMPLE));
    importing.go_to(Page::Parts);
    importing.set(Key::Weighed, "600");
    let battery = importing.parts().iter().position(|row| row.name == "battery").unwrap();
    importing.choose_part(Some(battery));
    importing.set(Key::PartMass, "190");
    importing.go_to(Page::Drive);
    for (key, text) in [
        (Key::Cells, "4"),
        (Key::Capacity, "1500"),
        (Key::BatteryResistance, "12"),
        (Key::Kv, "2400"),
        (Key::MotorResistance, "80"),
        (Key::NoLoadCurrent, "0.8"),
    ] {
        importing.set(key, text);
        assert_eq!(importing.wrong(key), None);
    }
    let settings = importing.settings();
    assert_eq!(settings.mass.weighed, Some(0.6));
    let battery_mass = settings.parts.iter().find(|own| own.path == "battery").unwrap().mass;
    assert_eq!(battery_mass, Some(0.19));
    let expected = BatterySettings { cells: 4, capacity: 1.5, resistance: 0.012 };
    assert_eq!(settings.battery, Some(expected));
    let motor = MotorSettings { kv: 2400.0, resistance: 0.08, no_load_current: 0.8 };
    assert_eq!(settings.motor, Some(motor));
    wait(&mut importing, Importing::is_ready);
    let plan = importing.draft().unwrap().unwrap();
    assert!((plan.mass() - 0.6).abs() < 1e-12);
    let [front, left] = [plan.center().x, plan.center().y];
    assert!(front.hypot(left) < 1e-9);
    assert_eq!(importing.parts()[battery].mass, "190 g");
    for key in [Key::Cells, Key::Capacity, Key::BatteryResistance] {
        importing.set(key, "");
    }
    assert_eq!(importing.settings().battery, None);
}

/// Whatever is up in the file is up in the picture, and a click on it finds the part.
#[test]
fn the_view_turns_with_the_axes_and_knows_what_is_clicked() {
    if !rustaerial_render::can_test() {
        return;
    }
    let mut importing = open(Path::new(EXAMPLE));
    let [long, wide, high] = importing.size().unwrap();
    importing.set(Key::Up, "+x");
    // z was in front of nobody, so another direction is in front now.
    wait(&mut importing, Importing::is_ready);
    let turned = importing.size().unwrap();
    assert!((turned[2] - long).abs() < 1e-9 && high < wide, "{turned:?}");
    importing.set(Key::Up, "+z");
    importing.set(Key::Front, "+x");
    wait(&mut importing, Importing::is_ready);

    importing.go_to(Page::Things);
    let size = [400, 300];
    importing.set_size(size);
    let camera = {
        let orbit = importing.orbit_mut().unwrap();
        orbit.above = 1.5;
        orbit.camera(None)
    };
    importing.set_size(size);
    // The middle of the vehicle is under the battery, seen from above.
    importing.choose_at(&camera, size, [200.0, 150.0]);
    let part = importing.chosen_part().unwrap();
    assert_eq!(importing.parts()[part].name, "battery");
    let started = Instant::now();
    let picture = loop {
        if let Some(picture) = importing.take_picture() {
            break picture.unwrap();
        }
        assert!(started.elapsed() < Duration::from_secs(60));
        std::thread::sleep(Duration::from_millis(2));
    };
    assert!(picture.moment.is_none());
    // In a corner is nothing.
    importing.choose_at(&camera, size, [1.0, 1.0]);
    assert_eq!((importing.chosen_part(), importing.chosen_thing()), (None, None));
}
