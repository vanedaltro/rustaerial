//! `rustaerial trim`, `linearize` and `sweep`, and what begins with their starts.

mod common;

use std::fs;

use common::{EXAMPLE, SAILPLANE, TILT_ROTOR, can_draw, folder, repository, run};
use serde_json::{Value, json};

/// The value with this name in a list of a trim.
fn of(list: &Value, name: &str) -> f64 {
    let item = list.as_array().unwrap().iter().find(|item| item["name"] == name);
    item.unwrap_or_else(|| panic!("no {name} in {list}"))["value"].as_f64().unwrap()
}

/// A start of `trim` holds for a run, in which nothing changes its height and speed.
#[test]
fn a_run_begins_with_the_start_of_a_trim() {
    let folder = folder();
    let trim = ["trim", EXAMPLE, "speed=6", "height=40", "--output", "cruise.json", "--json"];
    let trim = run(folder.path(), &trim);
    assert_eq!((trim.code, &*trim.err), (0, ""));
    let trim = trim.json();
    assert_eq!((&trim["trim"]["is_steady"], &trim["file"]), (&true.into(), &"cruise.json".into()));
    assert!((of(&trim["trim"]["flight"], "height") - 40.0).abs() < 1e-12);

    let flight = ["run", EXAMPLE, "--start", "cruise.json", "--seconds", "2", "--json"];
    let flown = run(folder.path(), &flight).json();
    let end = flown["final_state"].as_array().unwrap();
    let end = |path: &str| {
        end.iter().find(|value| value["path"] == path).unwrap()["data"].as_array().unwrap().clone()
    };
    let (position, velocity) = (end("body/chassis/position"), end("body/chassis/velocity"));
    assert!((position[0].as_f64().unwrap() - 12.0).abs() < 1e-4, "{position:?}");
    assert!((position[2].as_f64().unwrap() - 40.0).abs() < 1e-4, "{position:?}");
    assert!((velocity[0].as_f64().unwrap() - 6.0).abs() < 1e-5, "{velocity:?}");

    // What is typed counts more than the start.
    let set = [&flight[..], &["--set", "body/chassis/position/z=7"]].concat();
    let lower = run(folder.path(), &set).json();
    assert!(lower["final_state"].to_string().contains("7.0"), "{lower}");

    // The next trim can begin with it too, and with nothing to do it is there at once.
    let again = ["trim", EXAMPLE, "speed=6", "--start", "cruise.json", "--json"];
    let again = run(folder.path(), &again).json();
    assert!((of(&again["trim"]["flight"], "height") - 40.0).abs() < 1e-12);
}

#[test]
fn a_picture_shows_the_start_of_a_trim() {
    let folder = folder();
    if !can_draw(folder.path()) {
        return;
    }
    let trim = ["trim", TILT_ROTOR, "speed=14", "tilt_servo=30deg", "--output", "cruise.json"];
    assert_eq!(run(folder.path(), &trim).code, 0);
    let draw = |file: &str, more: &[&str]| {
        let usual = ["render", TILT_ROTOR, "--size", "160x120", "--output", file];
        let drawn = run(folder.path(), &[&usual[..], more].concat());
        assert_eq!(drawn.code, 0, "{drawn:?}");
        fs::read(folder.path().join(file)).unwrap()
    };
    assert!(draw("plain.png", &[]) != draw("cruise.png", &["--start", "cruise.json"]));
}

/// Too fast: the program names what is in the way and shows the nearest state, writes no start, and
/// a script sees it from the exit code.
#[test]
fn what_cannot_fly_is_said() {
    let folder = folder();
    let fast = ["trim", EXAMPLE, "speed=200", "--output", "fast.json"];
    let said = run(folder.path(), &fast);
    assert_eq!(said.code, 1, "{said:?}");
    assert!(said.out.contains("limit") && said.out.contains("What is left:"), "{}", said.out);
    assert!(!folder.path().join("fast.json").exists());
    let json = run(folder.path(), &[&fast[..], &["--json"]].concat());
    assert_eq!((json.code, &json.json()["trim"]["is_steady"]), (1, &false.into()));
    // No linear model without a steady flight, but one around any state.
    assert_eq!(run(folder.path(), &["linearize", EXAMPLE, "speed=200"]).code, 2);
    assert_eq!(run(folder.path(), &["linearize", EXAMPLE, "--no-trim"]).code, 0);
    // The load falls, whatever the drone does.
    let load = "examples/slung_load.xml";
    fs::copy(repository().join(load), folder.path().join(load)).unwrap();
    let tied = run(folder.path(), &["trim", load]);
    assert!(tied.code == 1 && tied.out.contains("tied to the body 'load'"), "{tied:?}");
}

/// The rotors of the example reach their speed in one step, and then nothing of it is left.
#[test]
fn what_is_gone_after_one_step_is_said() {
    let folder = folder();
    let linear = ["linearize", EXAMPLE, "--steps", "1"];
    let said = run(folder.path(), &linear).out;
    assert!(said.contains("is gone after one step") && !said.contains("in 0 s"), "{said}");
}

#[test]
fn starts_and_results_replace_only_what_they_may() {
    let folder = folder();
    let content = || fs::read(folder.path().join("hover.json")).unwrap();
    let trim = ["trim", EXAMPLE, "--output", "hover.json"];
    assert_eq!(run(folder.path(), &trim).code, 0);
    let before = content();
    let faster = ["trim", EXAMPLE, "speed=2", "--output", "hover.json"];
    let refused = run(folder.path(), &faster);
    assert!(refused.code == 1 && refused.err.contains("exists already"), "{refused:?}");
    assert!(content() == before);
    assert_eq!(run(folder.path(), &[&faster[..], &["--overwrite"]].concat()).code, 0);
    assert!(content() != before);
    // Not even then a file of the model.
    for command in [
        ["linearize", EXAMPLE, "--output", EXAMPLE, "--overwrite", "--no-trim"],
        ["sweep", EXAMPLE, "--over=speed=0,1", "--output", EXAMPLE, "--overwrite"],
        ["trim", EXAMPLE, "speed=0", "--output", EXAMPLE, "--overwrite"],
    ] {
        let model = fs::read(folder.path().join(EXAMPLE)).unwrap();
        assert_ne!(run(folder.path(), &command).code, 0);
        assert!(fs::read(folder.path().join(EXAMPLE)).unwrap() == model);
    }
    // A start of another model says what does not fit.
    let other = run(folder.path(), &["run", TILT_ROTOR, "--start", "hover.json"]);
    assert!(other.code != 0 && other.err.contains("body/chassis"), "{other:?}");
}

/// An aircraft glides, and its motion has the modes that every aircraft has.
#[test]
fn a_sailplane_glides_and_has_its_modes() {
    let folder = folder();
    let flight = ["--kind", "glide", "speed=20", "--keyframe", "launch", "--json"];
    let trim = run(folder.path(), &[&["trim", SAILPLANE][..], &flight].concat());
    assert_eq!(trim.code, 0, "{trim:?}");
    let trim = trim.json();
    let path = of(&trim["trim"]["flight"], "climb angle");
    assert!((-0.1..-0.01).contains(&path), "{path}");
    let linear = run(folder.path(), &[&["linearize", SAILPLANE][..], &flight].concat()).json();
    let modes = linear["linear"]["modes"].as_array().unwrap();
    let swinging = modes.iter().filter(|mode| mode["swing"].as_f64() > Some(0.01)).count();
    assert!(swinging >= 2, "{modes:?}");
}

/// The matrices of a `.mat` file of level 4, as its description says: for each five whole numbers,
/// the name, and the numbers column after column. Those of letters are left out.
fn read_mat(bytes: &[u8]) -> Vec<(String, Value)> {
    let mut matrices = Vec::new();
    let mut rest = bytes;
    while !rest.is_empty() {
        let (header, after) = rest.split_at(20);
        let header: Vec<_> = header
            .chunks(4)
            .map(|number| u32::from_le_bytes(number.try_into().unwrap()) as usize)
            .collect();
        let [kind, rows, columns, imaginary, letters] = header[..] else { unreachable!() };
        assert_eq!(imaginary, 0);
        let (name, after) = after.split_at(letters);
        let size = if kind == 0 { 8 } else { 1 };
        let (content, after) = after.split_at(rows * columns * size);
        rest = after;
        if kind != 0 {
            assert_eq!(kind, 51, "letters of one byte");
            continue;
        }
        let numbers: Vec<_> = content
            .chunks(8)
            .map(|number| f64::from_le_bytes(number.try_into().unwrap()))
            .collect();
        let row = |row: usize| -> Vec<f64> {
            (0..columns).map(|column| numbers[column * rows + row]).collect()
        };
        let name = std::str::from_utf8(name).unwrap().trim_end_matches('\0');
        matrices.push((name.to_owned(), json!((0..rows).map(row).collect::<Vec<_>>())));
    }
    matrices
}

/// `NumPy` reads the other kind of file in `linear_with_jsbsim.py` and `test_analysis.py`.
#[test]
fn a_linear_model_goes_into_a_file_for_matlab() {
    let folder = folder();
    let linear = ["linearize", EXAMPLE, "speed=5", "--output", "drone.mat", "--json"];
    let linear = run(folder.path(), &linear).json();
    let matrices = read_mat(&fs::read(folder.path().join("drone.mat")).unwrap());
    for name in ["A", "B", "C", "D"] {
        let (_, matrix) = matrices.iter().find(|(own, _)| own == name).unwrap();
        assert_eq!(*matrix, linear["linear"][name.to_lowercase()], "{name}");
    }
}

fn assert_near(found: &Value, expected: &Value, place: &str) {
    match (found, expected) {
        (Value::Number(found), Value::Number(expected)) => {
            let [found, expected] = [found, expected].map(|number| number.as_f64().unwrap());
            // A search ends within its tolerance, and not at the same last digit on every
            // processor.
            let most = 1e-7 + 1e-6 * expected.abs();
            assert!((found - expected).abs() <= most, "{place}: {found} is not {expected}");
        }
        (Value::Array(found), Value::Array(expected)) => {
            assert_eq!(found.len(), expected.len(), "{place}");
            for (number, (found, expected)) in found.iter().zip(expected).enumerate() {
                assert_near(found, expected, &format!("{place}/{number}"));
            }
        }
        (Value::Object(found), Value::Object(expected)) => {
            assert!(found.keys().eq(expected.keys()), "{place}");
            for (name, found) in found {
                assert_near(found, &expected[name], &format!("{place}/{name}"));
            }
        }
        _ => assert_eq!(found, expected, "{place}"),
    }
}

/// The Python package is tested without this program. Its `test_analysis.py` compares its numbers
/// with the same file. After a change that is right, run this test with `UPDATE=1`.
#[test]
fn the_numbers_are_those_that_python_has_to_give() {
    let folder = folder();
    let answer = |arguments: &[&str]| run(folder.path(), &[arguments, &["--json"]].concat()).json();
    let flight = ["speed=9", "climb angle=5deg", "tilt_servo=0.3"];
    let trim = answer(&[&["trim", TILT_ROTOR][..], &flight].concat());
    let linear = answer(&[&["linearize", TILT_ROTOR][..], &flight].concat());
    let over = ["--over", "speed=0,8,16", "--over", "tilt_servo=0,0.5"];
    let level = "angle of attack=-0.15..0.15";
    let sweep = answer(&[&["sweep", TILT_ROTOR, level][..], &over].concat());
    let marks = |name: &str| -> Value {
        let points = sweep["sweep"]["points"].as_array().unwrap();
        points.iter().map(|point| point[name].clone()).collect()
    };
    let linear = &linear["linear"];
    let found = json!({
        "numbers": trim["trim"]["numbers"],
        "power": trim["trim"]["power"],
        "states": linear["states"],
        "inputs": linear["inputs"],
        "a": linear["a"],
        "b": linear["b"],
        "is_steady": marks("is_steady"),
    });
    let file = repository().join("crates/rustaerial-cli/tests/data/steady.json");
    if std::env::var_os("UPDATE").is_some() {
        fs::write(&file, serde_json::to_string(&found).unwrap() + "\n").unwrap();
    }
    let expected: Value = serde_json::from_slice(&fs::read(&file).unwrap()).unwrap();
    assert_near(&found, &expected, "");
}
