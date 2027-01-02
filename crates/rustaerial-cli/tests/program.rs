//! What the program prints, writes and returns.

mod common;

use std::fs;
use std::io::Read;
use std::path::Path;
use std::process::Stdio;
use std::time::{Duration, Instant};

use common::{
    DRAWING, EXAMPLE, HOVER, Outcome, SAILPLANE, WAYPOINTS, can_draw, finish, folder, program,
    repository, run, words,
};
use rustaerial_session::{Change, Length, LoadRequest, RecordRate, RecordRequest, Session, Speed};
use serde_json::{Value, json};

/// The arguments of `run` for the example, with these behind them.
fn fly(folder: &Path, arguments: &[&str]) -> Outcome {
    run(folder, &[&["run", EXAMPLE, "--json"], &HOVER[..], arguments].concat())
}

fn final_value(answer: &Value, path: &str) -> Value {
    let state = answer["final_state"].as_array().unwrap();
    let value = state.iter().find(|value| value["path"] == path);
    value.unwrap_or_else(|| panic!("{path} is not in {answer}"))["data"].clone()
}

#[test]
fn a_first_flight_reports_its_end_and_writes_a_recording() {
    let folder = folder();
    let record = ["--seconds", "5", "--record", "flight.csv"];
    let outcome = run(folder.path(), &[&["run", EXAMPLE], &HOVER[..], &record].concat());
    assert_eq!(outcome.code, 0, "{outcome:?}");
    let Outcome { out, err, .. } = &outcome;
    for part in [
        "State after 5 s:\n",
        "\n  body/chassis/position ",
        "with 1 copy and 1 thread.",
        "\nRecorded 501 rows with 33 columns to flight.csv\n",
    ] {
        assert!(out.contains(part), "{part}: {out}");
    }
    assert_eq!(err, "");

    let text = fs::read_to_string(folder.path().join("flight.csv")).unwrap();
    let rows: Vec<Vec<&str>> = text.lines().map(|line| line.split(',').collect()).collect();
    assert_eq!((rows.len(), rows[501][0]), (502, "5.0"));

    // The same for programs. The last row of the recording is the final state.
    let answer = fly(folder.path(), &[]).json();
    let position = final_value(&answer, "body/chassis/position");
    let height = rows[0].iter().position(|name| *name == "body/chassis/position/z [m]").unwrap();
    assert_eq!(position[2].as_f64().unwrap(), rows[501][height].parse::<f64>().unwrap());
    assert!((position[2].as_f64().unwrap() - 1.0).abs() < 1e-3, "{position}");
    assert_eq!((&answer["summary"]["steps"], &answer["recording"]), (&json!(2500), &Value::Null));
}

/// The example falls to the floor, as its motors stand still.
#[test]
fn a_run_ends_with_what_touches() {
    let folder = folder();
    let answer = run(folder.path(), &["run", EXAMPLE, "--json", "--seconds", "2"]).json();
    let contacts = answer["contacts"].as_array().unwrap();
    assert_eq!(contacts.len(), 4);
    for contact in contacts {
        assert_eq!(contact["bodies"], json!(["body/world", "body/chassis"]));
        assert_eq!(contact["normal"], json!([0.0, 0.0, 1.0]));
        assert!((contact["force"][2].as_f64().unwrap() - 0.3 * 9.81).abs() < 1e-3, "{contact}");
    }
    assert_eq!(answer["first_touch"]["shapes"], json!(["shape/floor", "shape/@1"]));

    // In the air there is nothing to say.
    let above = run(folder.path(), &["run", EXAMPLE, "--seconds", "0.1"]);
    assert!(!above.out.contains("ontact") && !above.out.contains("touch"), "{above:?}");
    let answer = run(folder.path(), &["run", EXAMPLE, "--seconds", "0.1", "--json"]).json();
    assert_eq!((&answer["contacts"], &answer["first_touch"]), (&json!([]), &Value::Null));
}

#[test]
fn exceeded_limits_are_said_once() {
    let folder = folder();
    let most = ["run", EXAMPLE, "--seconds", "2", "--set", "contact/most=2"];
    let outcome = run(folder.path(), &most);
    assert_eq!(outcome.code, 0, "{outcome:?}");
    let warning = "warning: The simulation had more than 2 contacts at one moment";
    assert_eq!(outcome.err.matches(warning).count(), 1, "{outcome:?}");
    let answer = run(folder.path(), &[&most[..], &["--json"]].concat()).json();
    assert_eq!(answer["summary"]["warnings"].as_array().unwrap().len(), 1, "{answer}");
}

const WRONG: &str = "<mujoco>\n<worldbody>\n<body nam=\"a\"/></worldbody></mujoco>";

#[test]
fn a_script_gets_the_place_of_each_mistake() {
    let folder = folder();
    fs::write(folder.path().join("wrong.xml"), WRONG).unwrap();
    for command in [&["check"][..], &["run"], &["inspect"], &["bench"]] {
        let outcome = run(folder.path(), &[command, &["wrong.xml", "--json"]].concat());
        assert_eq!(outcome.code, 3, "{outcome:?}");
        let error = &outcome.json()["error"];
        assert_eq!(error["kind"], "model");
        let problem = &error["problems"][0];
        assert_eq!((&problem["file"], &problem["line"]), (&json!("wrong.xml"), &json!(3)));
        assert_eq!((&problem["element"], &problem["suggestion"]), (&json!("body"), &json!("name")));
        assert!(problem["message"].as_str().unwrap().contains("'nam'"), "{problem}");
    }
    // The same for people.
    let outcome = run(folder.path(), &["check", "wrong.xml"]);
    assert_eq!((outcome.code, &*outcome.out), (3, ""));
    let expected = "wrong.xml:3:7: error: <body>: unknown attribute 'nam'; did you mean 'name'?\n";
    assert!(outcome.err.starts_with(expected), "{}", outcome.err);
}

#[test]
fn every_kind_of_end_has_its_exit_code() {
    let folder = folder();
    fs::write(folder.path().join("there.csv"), "mine").unwrap();
    // MuJoCo itself only stores this attribute.
    let warns = "<mujoco><sensor>\n<clock noise=\"1\"/></sensor></mujoco>";
    fs::write(folder.path().join("warns.xml"), warns).unwrap();
    let fails = ["--set", "body/chassis/velocity/x=1e200", "--steps", "5"];
    for (arguments, code, kind) in [
        (&["check", "warns.xml"][..], 0, None),
        (&["run", "warns.xml", "--steps", "1"], 0, None),
        (&["check", "warns.xml", "--strict"], 3, Some("model")),
        (&["check", "missing.xml"], 3, Some("model")),
        (&["check"], 2, Some("usage")),
        (&["fly", EXAMPLE], 2, Some("usage")),
        (&["run", EXAMPLE, "--no-such-option"], 2, Some("usage")),
        (&["run", EXAMPLE, "--set", "body/chassis/mas=1"], 2, Some("usage")),
        (&["run", EXAMPLE, "--set", "body/chassis/mass=-1"], 2, Some("usage")),
        (&["run", EXAMPLE, "--set", "body/chassis/mass"], 2, Some("usage")),
        (&["run", EXAMPLE, "--set", "7:body/chassis/mass=1"], 2, Some("usage")),
        (&["run", EXAMPLE, "--seconds", "-1"], 2, Some("usage")),
        (&["run", EXAMPLE, "--seconds", "nan"], 2, Some("usage")),
        (&["run", EXAMPLE, "--timestep", "0"], 2, Some("usage")),
        (&["run", EXAMPLE, "--copies", "0"], 2, Some("usage")),
        (&["run", EXAMPLE, "--threads", "0"], 2, Some("usage")),
        (&["run", EXAMPLE, "--speed", "0"], 2, Some("usage")),
        (&["run", EXAMPLE, "--keyframe", "up"], 2, Some("usage")),
        (&["run", EXAMPLE, "--rate", "50"], 2, Some("usage")),
        (&["run", EXAMPLE, "--record", "a.csv", "--rate", "60"], 2, Some("usage")),
        (&["run", EXAMPLE, "--record", "a.txt"], 2, Some("usage")),
        (&["run", EXAMPLE, "--record", "there.csv"], 1, Some("other")),
        (&["run", EXAMPLE, "--record", "no/such/folder.csv"], 1, Some("other")),
        (&["bench", EXAMPLE, "--rounds", "0"], 2, Some("usage")),
        (&["render", EXAMPLE], 2, Some("usage")),
        (&["render", EXAMPLE, "--output", "a.png", "--size", "640"], 2, Some("usage")),
        (&["render", EXAMPLE, "--output", "a.png", "--size", "0x5"], 2, Some("usage")),
        (&["render", EXAMPLE, "--output", "a.png", "--camera", "eye"], 2, Some("usage")),
        (&["render", EXAMPLE, "--output", "a.png", "--camera", "@7"], 2, Some("usage")),
        (&["render", EXAMPLE, "--output", "there.csv"], 1, Some("other")),
        (&[&["run", EXAMPLE][..], &fails].concat(), 4, None),
        (&[&["run", EXAMPLE, "--copies", "2"][..], &fails].concat(), 4, None),
    ] {
        let outcome = run(folder.path(), arguments);
        assert_eq!(outcome.code, code, "{arguments:?}: {outcome:?}");
        // People see why. A failed simulation is a part of the result.
        let shown = if code == 4 { &outcome.out } else { &outcome.err };
        let words = ["failed", "error: ", "warning: "];
        assert!(words.iter().any(|word| shown.contains(word)), "{arguments:?}: {outcome:?}");
        let with_json = run(folder.path(), &[arguments, &["--json"]].concat());
        assert_eq!(with_json.code, code, "{arguments:?}: {with_json:?}");
        let answer = with_json.json();
        assert_eq!(answer["error"]["kind"].as_str(), kind, "{arguments:?}: {answer}");
        assert_eq!(answer["error"]["message"].is_string(), kind.is_some());
    }
    assert_eq!(fs::read_to_string(folder.path().join("there.csv")).unwrap(), "mine");
    assert!(!folder.path().join("a.csv").exists() && !folder.path().join("a.txt").exists());
    assert!(!folder.path().join("a.png").exists());
}

#[test]
fn a_failed_simulation_says_which_copy_and_when() {
    let folder = folder();
    let one = ["--copies", "3", "--set", "1:body/chassis/velocity/x=1e200", "--steps", "50"];
    let outcome = fly(folder.path(), &one);
    assert_eq!(outcome.code, 4, "{outcome:?}");
    let answer = outcome.json();
    let summary = &answer["summary"];
    assert_eq!((&summary["end"], &summary["steps"]), (&json!("completed"), &json!(50)));
    assert_eq!(summary["failures"].as_array().unwrap().len(), 1);
    assert_eq!(summary["failures"][0]["copy"], 1);

    let outcome = run(folder.path(), &[&["run", EXAMPLE][..], &one].concat());
    assert!(outcome.out.contains("\nCopy 1 failed at 0"), "{}", outcome.out);
}

#[test]
fn a_changed_mass_is_used_and_the_file_stays() {
    let folder = folder();
    let file = folder.path().join(EXAMPLE);
    let before = fs::read(&file).unwrap();
    let record = |name| ["--seconds", "1", "--record", name];
    let mass = ["--set", "body/chassis/mass=1.5"];
    let changed = fly(folder.path(), &[&mass[..], &record("changed.csv")].concat());
    assert_eq!(changed.code, 0, "{changed:?}");
    assert_eq!(changed.json()["model"]["mass"], 1.5);
    assert_eq!(fs::read(&file).unwrap(), before);

    // It flies like a file that says so, and not like the original.
    let text = String::from_utf8(before).unwrap();
    fly(folder.path(), &record("original.csv"));
    fs::write(&file, text.replace("mass=\"1.2\"", "mass=\"1.5\"")).unwrap();
    fly(folder.path(), &record("edited.csv"));
    let [changed, original, edited] = ["changed.csv", "original.csv", "edited.csv"]
        .map(|name| fs::read(folder.path().join(name)).unwrap());
    assert!(changed == edited && changed != original);
}

#[test]
fn start_step_duration_and_seed_can_be_set() {
    let folder = folder();
    let answer = fly(
        folder.path(),
        &[
            "--set",
            "body/chassis/position=0 0 20",
            "--set",
            "body/chassis/velocity/x=2",
            "--set",
            "drag/@0/coefficient=0",
            "--timestep",
            "0.001",
            "--seconds",
            "0.5",
            "--seed",
            "18446744073709551615",
        ],
    );
    let answer = answer.json();
    let model = &answer["model"];
    assert_eq!((&model["timestep"], &model["seed"]), (&json!(0.001), &json!(u64::MAX)));
    assert_eq!((&model["steps"], &model["time"]), (&json!(500), &json!(0.5)));
    // By hand: 0.5 s with 2 m/s and without drag.
    let position = final_value(&answer, "body/chassis/position");
    let [x, _, z] = [0, 1, 2].map(|axis: usize| position[axis].as_f64().unwrap());
    assert!((x - 1.0).abs() < 1e-9 && (z - 20.0).abs() < 1e-9, "{position}");

    let answer = fly(folder.path(), &["--steps", "7"]).json();
    assert_eq!(answer["summary"]["steps"], 7);
}

/// The other interfaces will call the session in the same way.
#[test]
fn a_session_and_the_program_write_the_same_recording() {
    let folder = folder();
    for (name, copies, threads) in
        [("one.csv", 1, "1"), ("many.csv", 20, "1"), ("many.parquet", 20, "3")]
    {
        let count = copies.to_string();
        let run = ["--seconds", "0.5", "--copies", &count, "--threads", threads, "--record", name];
        let different = ["--set", "0:body/chassis/velocity/x=1", "--set", "body/chassis/mass=1.3"];
        let outcome = fly(folder.path(), &[&different[..], &run].concat());
        assert_eq!(outcome.code, 0, "{outcome:?}");
        assert_eq!(outcome.json()["summary"]["threads"].to_string(), threads);

        let mut session = Session::load(&LoadRequest {
            copies,
            changes: vec![
                Change::new("actuator/*/control", 2.943),
                Change { copy: Some(0), ..Change::new("body/chassis/velocity/x", 1.0) },
                Change::new("body/chassis/mass", 1.3),
            ],
            settle_rotors: true,
            ..LoadRequest::file(folder.path().join(EXAMPLE))
        })
        .unwrap();
        let path = folder.path().join(format!("session-{name}"));
        let request = RecordRequest {
            path: path.clone(),
            format: None,
            values: Vec::new(),
            rate: RecordRate::Hertz(100.0),
            copies: None,
            overwrite: false,
        };
        session.start_recording(&request).unwrap();
        session.run(Length::Seconds(0.5), Speed::Fast).unwrap();
        session.finish_recording().unwrap();
        let same = fs::read(path).unwrap() == fs::read(folder.path().join(name)).unwrap();
        assert!(same, "{name}");
    }
}

/// The flight of the program is that of a session which changes the wind between two runs.
#[test]
fn the_wind_can_change_during_a_run() {
    let folder = folder();
    let answer = fly(
        folder.path(),
        &["--seconds", "1", "--at", "0.5 air/wind=0 0 0", "--at", "0.2 air/wind=6 0 0"],
    );
    let answer = answer.json();
    let settings = HOVER.iter().filter(|text| text.contains('='));
    let changes = settings.map(|text| Change::from_text(text).unwrap()).collect();
    let request = LoadRequest {
        changes,
        settle_rotors: true,
        ..LoadRequest::file(repository().join(EXAMPLE))
    };
    let mut session = Session::load(&request).unwrap();
    for (seconds, wind) in [(0.2, Some("6 0 0")), (0.3, Some("0 0 0")), (0.5, None)] {
        session.run(Length::Seconds(seconds), Speed::Fast).unwrap();
        if let Some(wind) = wind {
            session.change(&[Change::from_text(&format!("air/wind={wind}")).unwrap()]).unwrap();
        }
    }
    let velocity = session.read("body/chassis/velocity", 0).unwrap();
    assert_eq!(final_value(&answer, "body/chassis/velocity"), json!(velocity));
    assert!(final_value(&answer, "body/chassis/velocity")[0].as_f64().unwrap() > 0.01);
    // A mistake is found before the flight, and nothing is written.
    for (at, problem) in
        [("2 air/wind=1 0 0", "not in the run"), ("air/wind=1 0 0", "is not of the form")]
    {
        let words = ["--seconds", "1", "--at", at, "--record", "flight.csv"];
        let outcome = fly(folder.path(), &words);
        assert!(outcome.code != 0 && outcome.err.contains(problem), "{outcome:?}");
        assert!(!folder.path().join("flight.csv").exists());
    }
}

#[test]
fn several_threads_are_used_when_they_gain_and_the_output_says_so() {
    let folder = folder();
    let cores = std::thread::available_parallelism().unwrap().get();
    let threads = |arguments: &[&str]| {
        let summary = &fly(folder.path(), arguments).json()["summary"];
        usize::try_from(summary["threads"].as_u64().unwrap()).unwrap()
    };
    assert_eq!(threads(&["--steps", "10"]), 1);
    assert_eq!(threads(&["--steps", "10", "--copies", "4096"]), cores);
    assert_eq!(threads(&["--steps", "10", "--copies", "4096", "--threads", "2"]), 2);
    let outcome = run(folder.path(), &["run", EXAMPLE, "--steps", "1", "--threads", "3"]);
    assert!(outcome.out.contains(" with 1 copy and 3 threads."), "{}", outcome.out);
}

#[test]
fn a_search_lists_values_with_units() {
    let folder = folder();
    let outcome = run(folder.path(), &["inspect", EXAMPLE, "battery"]);
    let capacity = outcome.out.lines().find(|line| line.starts_with("battery/pack/capacity "));
    let columns: Vec<_> = capacity.unwrap().split_whitespace().take(3).collect();
    // 1.5 Ah.
    assert_eq!(columns, ["battery/pack/capacity", "5400", "C"]);

    let answer = run(folder.path(), &["inspect", EXAMPLE, "Battery", "--json"]).json();
    let found = answer["values"].as_array().unwrap();
    let all = run(folder.path(), &["inspect", EXAMPLE, "--all", "--json"]).json();
    let all = all["values"].as_array().unwrap();
    let of_battery = all.iter().filter(|v| v["path"].as_str().unwrap().starts_with("battery/"));
    let mut count = 0;
    for value in of_battery {
        assert!(found.contains(value) && value["unit"] != "", "{value}");
        count += 1;
    }
    assert!(count >= 8 && found.len() < all.len());

    let outcome = run(folder.path(), &["inspect", EXAMPLE, "nothing", "like", "this"]);
    assert_eq!((outcome.code, &*outcome.out), (0, "No value has all of: nothing like this\n"));
}

/// The names of all copies stand together in one cell of a table.
#[test]
fn a_model_with_very_many_names_can_be_inspected() {
    let folder = folder();
    let model = "<mujoco><worldbody><replicate count='5000' offset='1 0 0'><body name='arm'>\
                 <joint name='elbow'/><geom size='0.1' contype='0' conaffinity='0'/>\
                 <site name='s'/></body></replicate></worldbody>\
                 <sensor><jointpos name='angle_of_the_elbow' joint='elbow'/>\
                 <gyro name='gyroscope' site='s'/></sensor></mujoco>";
    fs::write(folder.path().join("many.xml"), model).unwrap();
    let outcome = run(folder.path(), &["inspect", "many.xml"]);
    assert_eq!(outcome.code, 0, "{}", outcome.err);
    assert!(outcome.out.lines().all(|line| !line.ends_with(' ')));
    let outcome = run(folder.path(), &["inspect", "many.xml", "--json"]);
    assert_eq!(outcome.code, 0, "{}", outcome.err);
}

#[test]
fn a_recording_replaces_only_what_it_may() {
    let folder = folder();
    let model = fs::read(folder.path().join(EXAMPLE)).unwrap();
    let record = |name, more: &[&str]| {
        fly(folder.path(), &[&["--steps", "5", "--record", name], more].concat())
    };
    assert_eq!(record("a.csv", &[]).code, 0);
    fs::write(folder.path().join("a.csv"), "mine").unwrap();
    let refused = record("a.csv", &[]);
    assert!(refused.code == 1 && refused.err.contains("exists already"), "{refused:?}");
    assert_eq!(fs::read_to_string(folder.path().join("a.csv")).unwrap(), "mine");
    assert_eq!(record("a.csv", &["--overwrite"]).code, 0);
    assert_ne!(fs::read_to_string(folder.path().join("a.csv")).unwrap(), "mine");

    // Never the model, whatever its name is.
    fs::write(folder.path().join("model.csv"), &model).unwrap();
    let onto_itself = ["run", "model.csv", "--record", "model.csv", "--overwrite"];
    assert_eq!(run(folder.path(), &onto_itself).code, 1);
    assert_eq!(fs::read(folder.path().join("model.csv")).unwrap(), model);
}

#[test]
fn a_refused_run_costs_no_file() {
    let folder = folder();
    let old = folder.path().join("old.csv");
    fs::write(&old, "mine").unwrap();
    for wrong in [
        &["--seconds=-1"][..],
        &["--seconds", "1e300"],
        &["--speed", "0"],
        &["--speed=-1"],
        &["--rate", "60"],
        &["--threads", "0"],
        &["--copies", "0"],
    ] {
        let replacing = [&["--record", "old.csv", "--overwrite"], wrong].concat();
        assert_eq!(fly(folder.path(), &replacing).code, 2, "{wrong:?}");
        assert_eq!(fs::read_to_string(&old).unwrap(), "mine", "{wrong:?}");
        let new = [&["--record", "new.csv"], wrong].concat();
        assert_eq!(fly(folder.path(), &new).code, 2, "{wrong:?}");
        assert!(!folder.path().join("new.csv").exists(), "{wrong:?}");
    }
}

#[test]
fn a_model_is_converted_there_and_back() {
    let folder = folder();
    let read = |name: &str| fs::read_to_string(folder.path().join(name)).unwrap();
    let to = |arguments: &[&str]| run(folder.path(), &[&["convert"], arguments].concat());
    let original = read(EXAMPLE);

    let outcome = to(&[EXAMPLE, "--to", "plain", "--output", "plain.xml", "--json"]);
    assert_eq!(outcome.code, 0, "{outcome:?}");
    assert_eq!(outcome.json()["written"], json!(["plain.xml"]));
    assert!(read("plain.xml").contains("\n  <aerial version=\"1\">"));
    assert_eq!(read(EXAMPLE), original);

    // Neither a file that exists nor the source, unless that was asked for.
    fs::write(folder.path().join("mine.xml"), "mine").unwrap();
    let refused = to(&["plain.xml", "--to", "portable", "--output", "mine.xml"]);
    assert_eq!((refused.code, read("mine.xml").as_str()), (1, "mine"));
    let plain = read("plain.xml");
    for name in ["plain.xml", "./plain.xml", "examples/../plain.xml"] {
        let refused = to(&["plain.xml", "--to", "portable", "--output", name, "--overwrite"]);
        assert!(refused.code == 1 && refused.err.contains("convert in place"), "{refused:?}");
    }
    assert_eq!(read("plain.xml"), plain);
    assert_eq!(to(&["plain.xml", "--to", "portable"]).code, 2);
    let replaced = ["plain.xml", "--to", "portable", "--output", "mine.xml", "--overwrite"];
    assert_eq!(to(&replaced).code, 0);

    assert_eq!(to(&["plain.xml", "--to", "portable", "--in-place"]).code, 0);
    let portable = read("plain.xml");
    assert!(portable.contains("<text name=\"rustaerial\"><![CDATA["));
    assert_eq!(read("mine.xml"), portable);
    let again = to(&["plain.xml", "--to", "portable", "--in-place", "--json"]);
    assert_eq!(again.json()["written"], json!([]));

    // All of them fly the same.
    for name in [EXAMPLE, "mine.xml"] {
        let record = format!("{}.csv", name.len());
        let flight =
            run(folder.path(), &[&["run", name], &HOVER[..], &["--record", &record]].concat());
        assert_eq!(flight.code, 0, "{flight:?}");
    }
    assert_eq!(read(&format!("{}.csv", EXAMPLE.len())), read("8.csv"));
    // Nothing else is left behind.
    let mut names: Vec<_> = fs::read_dir(folder.path())
        .unwrap()
        .map(|entry| entry.unwrap().file_name().into_string().unwrap())
        .collect();
    names.sort();
    assert_eq!(names, ["22.csv", "8.csv", "examples", "mine.xml", "plain.xml"]);
}

/// An aircraft of JSBSim works where other models do.
#[test]
fn an_aircraft_of_jsbsim_is_checked_flown_and_converted() {
    let folder = folder();
    let checked = run(folder.path(), &["check", SAILPLANE, "--strict", "--json"]);
    assert_eq!(checked.code, 0, "{checked:?}");
    let to = ["--to", "portable", "--output", "new.xml", "--keyframe", "launch", "--json"];
    let converted = run(folder.path(), &[&["convert", SAILPLANE][..], &to].concat());
    assert_eq!(converted.code, 0, "{converted:?}");
    assert_eq!(converted.json()["written"], json!(["new.xml"]));
    let fly = |file: &str, record: &str| {
        let flight = ["--keyframe", "launch", "--seconds", "20", "--record", record];
        let set = ["--set", "fcs/elevator-pos-rad=-0.01", "--json"];
        let end = run(folder.path(), &[&["run", file][..], &flight, &set].concat());
        assert_eq!(end.code, 0, "{end:?}");
        fs::read_to_string(folder.path().join(record)).unwrap()
    };
    let (before, after) = (fly(SAILPLANE, "before.csv"), fly("new.xml", "after.csv"));
    // To the last digit, which is more than the 1e-9 that the specification asks for.
    assert!(before.lines().count() > 1000 && before == after);
    // JSBSim could not read its file any more.
    let refused = run(folder.path(), &["convert", SAILPLANE, "--to", "plain", "--in-place"]);
    assert!(refused.code == 2 && refused.err.contains("name a new file"), "{refused:?}");

    if can_draw(folder.path()) {
        let draw = ["render", SAILPLANE, "--keyframe", "launch", "--size", "64x48"];
        let drawn = run(folder.path(), &[&draw[..], &["--output", "a.png"]].concat());
        assert_eq!(drawn.code, 0, "{drawn:?}");
        assert_eq!(png_size(&folder.path().join("a.png")), [64, 48]);
    }
}

/// Its controller gets a place as any other value, and lets go when it is switched off.
#[test]
fn a_model_with_a_controller_flies_where_it_is_told() {
    let folder = folder();
    let found = run(folder.path(), &["inspect", WAYPOINTS, "controller/pilot/x"]);
    assert!(found.code == 0 && found.out.contains("along the x axis of the world"), "{found:?}");
    let height_and_place = |set: &[&str]| {
        let sets = set.iter().flat_map(|set| ["--set", set]);
        let flight = ["run", WAYPOINTS, "--seconds", "8", "--record", "way.csv", "--overwrite"];
        let value = ["--value", "body/drone/position"];
        let all: Vec<_> = flight.into_iter().chain(value).chain(sets).collect();
        let end = run(folder.path(), &all);
        assert_eq!(end.code, 0, "{end:?}");
        let rows = fs::read_to_string(folder.path().join("way.csv")).unwrap();
        let last = rows.lines().last().unwrap().rsplit(',').take(3);
        last.map(|number| number.parse::<f64>().unwrap()).collect::<Vec<_>>()
    };
    let end = height_and_place(&["controller/pilot/x=2", "controller/pilot/z=3"]);
    for (is, shall) in end.iter().zip([3.0, 0.0, 2.0]) {
        assert!((is - shall).abs() < 0.05, "{end:?}");
    }
    let fallen = height_and_place(&["controller/pilot/execute=0"]);
    assert!(fallen[0] < 0.2, "{fallen:?}");
}

#[test]
fn the_examples_in_the_help_work() {
    let folder = folder();
    let mut count = 0;
    let commands = [
        "check",
        "run",
        "render",
        "convert",
        "import",
        "inspect",
        "bench",
        "trim",
        "linearize",
        "sweep",
    ];
    for command in commands {
        let help = run(folder.path(), &[command, "--help"]);
        assert_eq!((help.code, &*help.err), (0, ""));
        let (_, examples) = help.out.split_once("Examples:").unwrap();
        let examples = examples.replace("\\\n", "");
        if command == "render" && !can_draw(folder.path()) {
            count += 3;
            continue;
        }
        for line in examples.lines().map(str::trim).filter(|line| line.starts_with("rustaerial ")) {
            let mut words = words(line);
            if command == "bench" {
                // The usual number of rounds takes seconds.
                words.extend(["--rounds", "1"].map(String::from));
            }
            let words: Vec<_> = words[1..].iter().map(String::as_str).collect();
            let outcome = run(folder.path(), &words);
            assert_eq!(outcome.code, 0, "{line}: {outcome:?}");
            count += 1;
        }
    }
    assert_eq!(count, 30);
    let help = run(folder.path(), &["--help"]).out;
    for (code, meaning) in [(0, "Success"), (2, "Wrong use"), (3, "The model"), (4, "The sim")] {
        assert!(help.contains(&format!("\n  {code}  {meaning}")), "{help}");
    }
}

/// What somebody knows about the drone of the drawing: its mass, and what is written on its
/// battery and motors.
const KNOWN: [&str; 7] =
    ["--accept", "--weighed", "0.45", "--battery", "4,1.5,0.012", "--motor", "2400,0.08,0.8"];

/// From the drawing to a flight, by doing what the program says.
#[test]
fn a_drawing_becomes_a_model_that_hovers() {
    let folder = folder();
    let made =
        run(folder.path(), &[&["import", DRAWING, "--output", "new drone"], &KNOWN[..]].concat());
    assert_eq!(made.code, 0, "{made:?}");
    let model = folder.path().join("new drone/quadcopter.xml");
    let text = fs::read_to_string(&model).unwrap();
    // What nobody measured is said to be an estimate.
    let estimate =
        text.lines().position(|line| line.contains("<!-- Estimated: the areas are")).unwrap();
    assert!(text.lines().nth(estimate + 1).unwrap().contains("<drag body=\"quadcopter\" area="));

    let (_, fly) =
        made.out.split_once("To let it hover 1 m above the floor:\n  rustaerial ").unwrap();
    let arguments = words(fly.trim());
    let arguments: Vec<_> = arguments.iter().map(String::as_str).collect();
    let end = run(folder.path(), &[&arguments[..], &["--seconds", "5", "--json"]].concat());
    assert_eq!(end.code, 0, "{end:?}");
    let end = end.json();
    assert_eq!(end["warnings"], json!([]), "a model without problems");
    let position = final_value(&end, "body/quadcopter/position");
    for (own, wanted) in [0.0, 0.0, 1.0].into_iter().enumerate() {
        let found = position[own].as_f64().unwrap();
        assert!((found - wanted).abs() < 1e-3, "{position}");
    }
    let mass = &end["model"]["mass"];
    assert!((mass.as_f64().unwrap() - 0.45).abs() < 1e-8, "{mass}");
    assert_eq!(fs::read_to_string(&model).unwrap(), text, "nobody edited it");
}

/// All files in a folder with their names.
fn content(folder: &Path) -> Vec<(String, Vec<u8>)> {
    let mut files = Vec::new();
    for entry in fs::read_dir(folder).unwrap().map(Result::unwrap) {
        let name = entry.file_name().into_string().unwrap();
        if entry.path().is_dir() {
            let inner = content(&entry.path());
            files.extend(inner.into_iter().map(|(own, bytes)| (format!("{name}/{own}"), bytes)));
        } else {
            files.push((name, fs::read(entry.path()).unwrap()));
        }
    }
    files.sort();
    files
}

#[test]
fn an_import_can_be_repeated() {
    let folder = folder();
    let at = |arguments: &[&str]| run(folder.path(), &[&["import"], arguments].concat());

    // Without an output it only looks. Whoever wants the numbers gets all of them.
    let looked = at(&[DRAWING, "--json"]).json();
    assert_eq!(fs::read_dir(folder.path()).unwrap().count(), 1);
    assert_eq!(looked["parts"].as_array().unwrap().len(), 11);
    let rotor = &looked["settings"]["rotor"][0];
    assert_eq!((&rotor["name"], &rotor["confirmed"]), (&json!("front_left"), &json!(false)));
    assert!(rotor["reason"].as_str().unwrap().contains("propeller"), "{rotor}");
    assert_eq!((&looked["vehicle"]["rotors"], &looked["model"]), (&json!([]), &Value::Null));

    let made = at(&[&[DRAWING, "--output", "one"], &KNOWN[..]].concat());
    assert_eq!(made.code, 0, "{made:?}");
    let first = content(&folder.path().join("one"));
    assert_eq!(first.len(), 10);
    // The settings are all that a second one needs, in a folder that is as deep.
    let again = at(&["one/quadcopter.import.toml", "--output", "two", "--json"]);
    assert_eq!(content(&folder.path().join("two")), first);
    let again = again.json();
    // The sum of the parts, whose last digit depends on how the program was built. The file has
    // fewer digits.
    let mass = again["vehicle"]["mass"].as_f64().unwrap();
    assert!((mass - 0.45).abs() < 1e-15, "{mass}");
    assert_eq!(again["model"]["files"].as_array().unwrap().len(), 10);

    // Files are only replaced by who asks for that.
    let refused = at(&[DRAWING, "--accept", "--output", "one"]);
    assert_eq!((refused.code, refused.err.contains("already there")), (1, true), "{refused:?}");
    assert_eq!(content(&folder.path().join("one")), first);
    let replaced =
        at(&["one/quadcopter.import.toml", "--weighed", "0.6", "--output", "one", "--overwrite"]);
    assert_eq!(replaced.code, 0, "{replaced:?}");
    let settings = fs::read_to_string(folder.path().join("one/quadcopter.import.toml")).unwrap();
    assert!(settings.contains("weighed = 0.6"), "{settings}");
}

#[test]
fn an_import_says_what_is_wrong_and_what_to_do() {
    let folder = folder();
    let drawing = fs::read_to_string(folder.path().join(DRAWING)).unwrap();
    let wavy = drawing.replacen("CYLINDRICAL_SURFACE", "WAVY_SURFACE", 1);
    fs::write(folder.path().join("wavy.step"), wavy).unwrap();
    // Two triangles, which have no unit and no volume.
    let sheet = "solid a\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 9 0 0\n\
                 vertex 9 9 0\nendloop\nendfacet\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\n\
                 vertex 9 9 0\nvertex 0 9 0\nendloop\nendfacet\nendsolid a\n";
    fs::write(folder.path().join("sheet.stl"), sheet).unwrap();
    for (arguments, code, parts) in [
        (&["wavy.step"][..], 3, &["part `frame`", "WAVY_SURFACE"][..]),
        (&["sheet.stl", "--output", "a"], 3, &["does not say its unit", "'unit' in the settings"]),
        (&["sheet.stl", "--unit", "mm", "--output", "a"], 3, &["no part has a known volume"]),
        (&["missing.step"], 3, &["missing.step: cannot be read"]),
        (&["drone.sldprt"], 3, &["export it as STEP"]),
        (&[DRAWING, "--unit", "yard"], 2, &["mm, cm, m, inch or ft"]),
        (&[DRAWING, "--weighed", "0"], 2, &["'weighed' in 'mass' must be above zero"]),
        (&[DRAWING, "--motor", "2400", "--output", "a"], 2, &["two or three numbers"]),
        (&[DRAWING, "--motor", "2400,0.1", "--output", "a"], 3, &["needs a 'battery'"]),
        (&[DRAWING, "--overwrite"], 2, &["--output"]),
    ] {
        let outcome = run(folder.path(), &[&["import"], arguments].concat());
        assert_eq!(outcome.code, code, "{outcome:?}");
        for part in parts {
            assert!(outcome.err.contains(part), "{part}: {outcome:?}");
        }
    }
    assert!(!folder.path().join("a").exists());
    // Looking is possible before the unit is known.
    let looked = run(folder.path(), &["import", "sheet.stl"]);
    assert_eq!(looked.code, 0);
    assert!(looked.out.contains("There can be no model yet"), "{looked:?}");
    assert!(looked.out.contains("the whole is 9 mm x 9 mm x 0 mm"), "{looked:?}");
}

/// The width and height in the head of a PNG file.
fn png_size(path: &Path) -> [u32; 2] {
    let bytes = fs::read(path).unwrap();
    assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
    [16, 20].map(|at| u32::from_be_bytes(bytes[at..at + 4].try_into().unwrap()))
}

/// It needs something that draws, but no display.
#[test]
fn a_picture_is_drawn_as_the_model_is_at_that_moment() {
    let folder = folder();
    if !can_draw(folder.path()) {
        return;
    }
    let at = |name: &str| folder.path().join(name);
    let draw = |name: &str, more: &[&str]| {
        let command = ["render", EXAMPLE, "--output", name, "--size", "160x120"];
        run(folder.path(), &[&command[..], more].concat())
    };
    let outcome = draw("start.png", &[]);
    assert_eq!((outcome.code, &*outcome.err), (0, ""), "{outcome:?}");
    assert!(outcome.out.starts_with("Drew start.png with 160 by 120 pixels, after 0 s\n"));
    assert_eq!(png_size(&at("start.png")), [160, 120]);

    // Nothing is replaced without being asked.
    let before = fs::read(at("start.png")).unwrap();
    let outcome = draw("start.png", &["--seconds", "0.3"]);
    assert_eq!(outcome.code, 1, "{outcome:?}");
    assert!(outcome.err.contains("exists"), "{outcome:?}");
    assert_eq!(fs::read(at("start.png")).unwrap(), before);

    // The picture follows the simulation, and the same state gives the same picture.
    let turned = ["--set", "body/chassis/angular_velocity/z=2", "--seconds", "0.2", "--json"];
    let answer = draw("later.png", &turned).json();
    assert_eq!((&answer["time"], &answer["picture"]["width"]), (&json!(0.2), &json!(160)));
    assert!(!answer["picture"]["device"].as_str().unwrap().is_empty(), "{answer}");
    draw("again.png", &turned);
    let later = fs::read(at("later.png")).unwrap();
    assert_ne!(later, before);
    assert_eq!(fs::read(at("again.png")).unwrap(), later);

    // Arrows for the wind, also for one that came on the way.
    let windy = [&turned[..], &["--at", "0.1 air/wind=9 0 0"]].concat();
    let plain = draw("windy.png", &windy).json();
    assert!(plain["scales"].is_null(), "{plain}");
    let answer = draw("arrows.png", &[&windy[..], &["--show", "wind,centers"]].concat()).json();
    assert!(answer["scales"][0].as_str().unwrap().contains("m/s"), "{answer}");
    let [windy, arrows] = ["windy.png", "arrows.png"].map(|name| fs::read(at(name)).unwrap());
    assert_ne!(windy, arrows);

    // After a failure, the picture is that of the last valid state.
    let fails = ["--set", "body/chassis/velocity/x=1e200", "--seconds", "0.1"];
    let outcome = draw("failed.png", &fails);
    assert_eq!(outcome.code, 4, "{outcome:?}");
    assert!(outcome.out.contains("failed") && at("failed.png").exists(), "{outcome:?}");
}

#[test]
fn a_benchmark_says_what_its_numbers_depend_on() {
    let folder = folder();
    let bench = ["bench", EXAMPLE, "--copies", "1,16", "--threads", "1,2", "--rounds", "2"];
    let outcome = run(folder.path(), &bench);
    assert_eq!(outcome.code, 0, "{outcome:?}");
    assert!(outcome.out.contains("\n| 16 | 64 | 2 | 10 | "), "{}", outcome.out);

    let outcome = run(folder.path(), &[&bench[..], &["--json"]].concat());
    let answer = outcome.json();
    let results = answer["results"].as_array().unwrap();
    let combinations: Vec<_> =
        results.iter().map(|line| (line["copies"].as_u64(), line["threads"].as_u64())).collect();
    let expected = [(1, 1), (1, 2), (16, 1), (16, 2)];
    assert_eq!(combinations, expected.map(|(copies, threads)| (Some(copies), Some(threads))));
    for line in results {
        let [least, lower, median, upper] = ["least", "lower_quarter", "median", "upper_quarter"]
            .map(|name| line[name].as_f64().unwrap());
        assert!(0.0 < least && least <= lower && lower <= median && median <= upper, "{line}");
    }
    assert_eq!((&answer["integrator"], &answer["timestep"]), (&json!("rk4"), &json!(0.002)));
    assert!(answer["machine"]["cores"].as_u64().unwrap() > 0);
    assert!(answer["machine"]["processor"].is_string() || cfg!(not(target_os = "macos")));
    assert!(answer["build"]["compiler"].as_str().unwrap().starts_with("rustc "), "{answer}");
    // Tests are usually built without full optimisation.
    let is_optimized = answer["build"]["is_optimized"].as_bool().unwrap();
    assert!(!is_optimized || cfg!(not(debug_assertions)));
    assert_eq!(outcome.err.contains("without full optimisation"), !is_optimized);
}

#[test]
fn a_reader_that_goes_away_is_no_error() {
    let folder = folder();
    let mut child = program(folder.path())
        .args(["inspect", EXAMPLE, "--all", "--json"])
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    // Before the program has loaded the model, so nothing can be written.
    drop(child.stdout.take());
    let mut err = String::new();
    child.stderr.take().unwrap().read_to_string(&mut err).unwrap();
    assert_eq!((child.wait().unwrap().code(), &*err), (Some(0), ""));
}

#[test]
fn a_run_that_is_stopped_leaves_its_recording() {
    let folder = folder();
    let path = folder.path().join("flight.csv");
    let endless = ["--speed", "1", "--seconds", "1000", "--record", "flight.csv"];
    let mut child = program(folder.path())
        .args([&["run", EXAMPLE][..], &endless].concat())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .unwrap();
    let started = Instant::now();
    while fs::read_to_string(&path).unwrap_or_default().lines().count() < 20 {
        assert!(started.elapsed() < Duration::from_secs(20), "nothing was recorded");
        std::thread::sleep(Duration::from_millis(10));
    }
    child.kill().unwrap();
    child.wait().unwrap();
    let text = fs::read_to_string(&path).unwrap();
    assert!(text.ends_with('\n'));
    let columns = text.lines().next().unwrap().split(',').count();
    assert!(text.lines().all(|line| line.split(',').count() == columns));
}

/// Colours and moving lines would be rubbish in a file or an old terminal.
#[test]
fn the_output_is_plain_text() {
    let folder = folder();
    for arguments in [&["--help"][..], &["run"], &["run", EXAMPLE], &["inspect", EXAMPLE]] {
        let mut command = program(folder.path());
        command.args(arguments).env("CLICOLOR_FORCE", "1").env("TERM", "xterm-256color");
        let Outcome { out, err, .. } = finish(&mut command);
        assert!(!(out + &err).contains(['\u{1b}', '\r']));
    }
}
